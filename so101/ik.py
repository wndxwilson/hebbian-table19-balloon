"""IK for the 5-DoF SO-101.

A grasp is a point between the jaws plus a pitch (angle below horizontal) and a roll.
On this arm pitch = lift + elbow + wrist_flex and roll = wrist_roll, so only pan, lift and
elbow need solving. With roll 0 the jaws close horizontally with the wrist camera on top,
and an upright cup stays upright for as long as the pitch is held.
"""
import threading

import mujoco
import numpy as np

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
FIXED_JAW_X = -0.0058   # inner face of the soft fixed finger in the gripper frame
PINCH_Z = -0.092         # how far down the fingers the cup sits
ROLL0 = -np.pi / 2 + 0.04868   # wrist_roll at which the jaws close exactly horizontally


class ArmIK:
    def __init__(self, model, prefix="", gripper_body="gripper_link"):
        self.m, self.d = model, mujoco.MjData(model)
        self.lock = threading.RLock()       # placements are worked out in a background thread
        self.jid = [model.joint(prefix + j).id for j in JOINTS]
        self.q = np.array([model.jnt_qposadr[j] for j in self.jid])
        self.v = np.array([model.jnt_dofadr[j] for j in self.jid])
        self.lo, self.hi = model.jnt_range[self.jid].T + [[0.01], [-0.01]]
        self.body = model.body(prefix + gripper_body).id

    def fk(self, q, radius):
        """Point between the jaws for a cup of this radius, and the gripper rotation."""
        with self.lock:
            self.d.qpos[self.q] = q
            mujoco.mj_kinematics(self.m, self.d)
            mujoco.mj_comPos(self.m, self.d)
            R = self.d.xmat[self.body].reshape(3, 3).copy()
            return self.d.xpos[self.body] + R @ [FIXED_JAW_X + radius, 0, PINCH_Z], R

    def solve(self, p, pitch, roll=0.0, radius=0.025, seed=None, iters=60):
        """Joint angles reaching p within 0.5 mm, or None if the arm cannot."""
        with self.lock:
            jp = np.zeros((3, self.m.nv))
            starts = [] if seed is None else [np.asarray(seed)[:3]]
            starts += [np.array(s) for s in ((0, -.3, .6), (0, .6, -.2), (0, -1.2, 1.3), (0, 0, 1.3))]
            for s in starts:
                u, best, stall = s.astype(float), np.inf, 0
                for _ in range(iters):
                    q = np.array([*u, pitch - u[1] - u[2], roll + ROLL0])
                    x, _ = self.fk(q, radius)
                    e = p - x
                    if np.linalg.norm(e) < 5e-4:
                        if np.all(q >= self.lo) and np.all(q <= self.hi):
                            return q
                        break
                    stall = 0 if np.linalg.norm(e) < .9 * best else stall + 1
                    best = min(best, np.linalg.norm(e))
                    if stall > 4:
                        break       # not getting closer: out of reach from this start
                    mujoco.mj_jac(self.m, self.d, jp, None, x, self.body)
                    Jq = jp[:, self.v]
                    J = np.column_stack([Jq[:, 0], Jq[:, 1] - Jq[:, 3], Jq[:, 2] - Jq[:, 3]])
                    du = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(3), e)
                    u = np.clip(u + np.clip(du, -.3, .3), self.lo[:3], self.hi[:3])
            return None


BOX_PITCHES = np.radians([85, 80, 75, 70, 65, 60])


def grasp_box(ik, at, heading, radius, gap, pan_x, lift=.08, pitches=BOX_PITCHES):
    """Joints above, around and gripping a box at (x, y, z), with the jaws square to its faces. None if out of reach."""
    at = np.array(at, float)
    turn = heading - np.arctan2(at[1], at[0] - pan_x)
    turn = (turn + np.pi / 4) % (np.pi / 2) - np.pi / 4     # a box has four sides: turn the wrist as little as possible
    for pitch in pitches:
        poses = [ik.solve(at + [0, 0, up], pitch, turn, radius + g) for up, g in ((lift, gap), (0, gap), (0, 0))]
        if all(p is not None for p in poses):
            return poses
    return None
