"""What the arm can do with a block: pick and place it, or push it with the side of the finger."""
import itertools

import mujoco
import numpy as np

from so101.ik import ROLL0, ArmIK, grasp_box
from so101.model import arm_model

from . import layout as L

OPEN, CLOSED = 0.46, 0.0        # jaw angles: around a block, and squeezing it
SIDE = 0.010                    # gap beside the fixed finger on the way down
CARRY = 0.085                   # lift this much: the block passes well over the wall
TIP = 0.021                     # pinch point height while pushing, with the fingertips just above the table
FACE = 0.008                    # from the middle of the finger to the side that pushes
BEHIND = L.SIZE * .71 + FACE + .010     # come down this far behind the block's middle, whichever way it is turned
SHIFTS = (0.0, .010, -.005)      # push this far off-centre, to keep the finger or the jaw out of the wall
PITCHES = np.radians([88, 84, 80, 76, 72, 68, 64, 60])


class Skills:
    def __init__(self, robot, speed=1.6):
        self.robot, self.speed = robot, speed
        half = (L.WALL_LENGTH / 2 + .003, L.WALL_THICK / 2 + .003, L.WALL_HEIGHT / 2 + .002)
        self.model = arm_model([("wall", (L.WALL_X, 0, L.WALL_HEIGHT / 2), half)])
        self.ik, self.ghost = ArmIK(self.model), mujoco.MjData(self.model)
        self.wall = self.model.geom("wall").id
        self.jaw = int(self.model.joint("gripper").qposadr[0])
        self.tuck = self.ik.solve(np.array([L.PAN_X + .15, 0, .22]), np.radians(40))

    def bumps_wall(self, q, jaw):
        """Would the arm touch the wall in this pose?"""
        d = self.ghost
        d.qpos[self.ik.q], d.qpos[self.jaw] = q, jaw
        mujoco.mj_kinematics(self.model, d)
        mujoco.mj_collision(self.model, d)
        return any(self.wall in (d.contact[i].geom1, d.contact[i].geom2) for i in range(d.ncon))

    async def out_of_view(self, side=-1):
        """Hand pulled in and turned aside, so the camera above sees the whole table."""
        await self.robot.move([side * np.radians(85), *self.tuck[1:]], speed=self.speed, purpose="out of the camera's view")

    async def rise(self):
        """Straight up after a stop, before going anywhere else."""
        q = await self.robot.joints()
        p, _ = self.ik.fk(q, 0)
        for height in (.14, .12, .10):
            for lean in np.radians([0, 10, 20, 30]):
                if p[2] >= height:
                    return
                up = self.ik.solve(np.array([p[0], p[1], height]), q[1] + q[2] + q[3] - lean, q[4] - ROLL0, 0)
                if up is not None:
                    return await self.robot.move(up, speed=self.speed * .6, purpose="rise")

    # -- pick and place ------------------------------------------------------------------
    def pick_poses(self, block, goal):
        """Poses at the block and at the goal with one hand pitch for both, because a held block can't change pitch."""
        for pitch in PITCHES[1:]:
            a, b = (grasp_box(self.ik, (x, y, L.SIZE / 2 + L.GRIP_UP), th, L.SIZE / 2, SIDE, L.PAN_X, CARRY, [pitch])
                    for x, y, th in (block, (*goal, L.facing(*goal))))
            if a and b:
                return a, b
        return None

    async def pick(self, poses, on_down=lambda: None):
        above, around, grip = poses
        r = self.robot
        await r.move(above, speed=self.speed, purpose="above the block", jaws=OPEN)
        await r.gripper(OPEN)
        on_down()
        await r.move(around, speed=self.speed * .6, purpose="down")
        await r.move(grip, speed=.5, purpose="against the block")
        await r.gripper(CLOSED)

    async def lift(self, poses):
        await self.robot.move(poses[0], speed=self.speed * .5, purpose="lift")

    async def carry(self, poses):
        above, _, grip = poses
        await self.robot.move(above, speed=self.speed * .5, purpose="carry over the wall")
        await self.robot.move(grip, speed=self.speed * .4, purpose="lower")

    async def let_go(self, poses):
        above, around, _ = poses
        r = self.robot
        await r.gripper(OPEN)
        await r.move(around, speed=.5, purpose="let go")
        await r.move(above, speed=self.speed, purpose="up")

    # -- push ----------------------------------------------------------------------------
    def finger_pose(self, p, d, pitch, sign, jaw):
        """Joints with the finger's side square to direction d at point p, or None if out of reach or in the wall."""
        lo, hi, roll = self.ik.lo[4] - ROLL0, self.ik.hi[4] - ROLL0, 0.0
        a = sign * np.array([*d, 0.0])
        for _ in range(5):
            q = self.ik.solve(np.array(p, float), pitch, roll, 0)
            if q is None:
                return None
            _, R = self.ik.fk(q, 0)
            roll += np.arctan2(np.cross(R[:, 1], a) @ R[:, 2], R[:, 1] @ a)
            roll = lo + (roll - lo) % (2 * np.pi)
            if roll > hi:
                return None
        q = self.ik.solve(np.array(p, float), pitch, roll, 0)
        return None if q is None or self.bumps_wall(q, jaw) else q

    def push_poses(self, start, end, jaw=0.3):
        """Poses for one straight push: above, down behind the block, along, and up again. None if it can't be done."""
        start, end = np.array(start[:2]), np.array(end[:2])
        d = (end - start) / np.linalg.norm(end - start)
        first, last = start - d * BEHIND, end - d * (L.SIZE / 2 + FACE)
        n = max(2, int(np.ceil(np.linalg.norm(last - first) / .015)) + 1)
        for shift, pitch, sign in itertools.product(SHIFTS, PITCHES, (1, -1)):
            # the fixed finger is on the hand's -X side: `across` points from it to the jaw
            across = sign * np.array([d[1], -d[0]]) * shift
            along = []
            for p in np.linspace(first, last, n) + across:
                q = self.finger_pose((*p, TIP), d, pitch, sign, jaw)
                if q is None or along and np.abs(q - along[-1]).max() > .5:
                    break
                along.append(q)
            else:
                back = last - d * .012
                ends = [self.finger_pose((*p, z), d, pitch, sign, jaw) for p, z in ((first + across, .10), (back + across, TIP), (back + across, .10))]
                if all(q is not None for q in ends):
                    return ends[0], along, ends[1], ends[2]
        return None

    async def push(self, poses):
        above, along, back, up = poses
        r = self.robot
        await r.move(above, speed=self.speed, purpose="behind the block")
        await r.move(along[0], speed=self.speed * .6, purpose="down")
        await r.move(*along[1:], speed=self.speed * .35, purpose="push")
        await r.move(back, up, speed=self.speed * .6, purpose="back away")

