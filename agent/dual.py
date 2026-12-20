"""Wall-free cooperative lift. Each closed hand presses on one face of the free cube."""
import asyncio

import mujoco
import numpy as np
from openai import APIError

from so101.ik import ArmIK, FIXED_JAW_X, JOINTS
from so101.model import arm_model, arm_spec
from so101.robot import MotionFailed
from . import decision, layout as L
from .eyes import find_block, table_point
from .orchestrator import Orchestrator


def paired_path(start, block, goal):
    """World poses become mirrored local targets. Check both arms in the same collision model."""
    ik = ArmIK(arm_model())
    spec = mujoco.MjSpec()
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=L.TABLE_CENTRE, size=L.TABLE_HALF)
    for name, pos, quat in (("left", 0., [1,0,0,0]), ("right", L.BASE_SPACING, [0,0,0,1])):
        frame = spec.worldbody.add_frame(pos=[pos,0,0], quat=quat)
        arm = arm_spec()
        for option in ("cone", "impratio", "iterations", "ls_iterations", "timestep", "integrator"):
            setattr(spec.option, option, getattr(arm.option, option))
        frame.attach_body(arm.worldbody.first_body(), name + "_", "")
    model = spec.compile()
    data = mujoco.MjData(model)
    indices = [model.joint(a+"_"+j).qposadr[0] for a in ("left","right") for j in JOINTS]

    def pair(point, height, gap):
        targets = []
        for x, y in (point, (L.BASE_SPACING-point[0], -point[1])):
            # Roll the boards outwards. The two fingers present their broad side to the cube.
            x -= L.SIZE/2 + L.FINGER_SIDE + gap
            roll = np.pi - np.arctan2(y, x-L.PAN_X)
            q = ik.solve([x, y, L.TIP_HEIGHT+height], L.DUAL_PITCH, roll, -FIXED_JAW_X)
            if q is None:
                raise MotionFailed("Outside the shared workspace.")
            targets.append(q)
        return np.array(targets)

    press = -L.COMPRESSION
    steps = [
        ("align on opposite sides", .65, [pair(block, L.CARRY, L.SEPARATION)]),
        ("descend", .4, [pair(block, 0., L.SEPARATION)]),
        ("press inward", .26, [pair(block, 0., press)]),
        ("lift together", .32, [pair(block, L.CARRY, press)]),
        ("carry together", .35, [pair(p, L.CARRY, press) for p in
                                np.linspace(block, goal, 1+int(np.ceil(np.linalg.norm(goal-block)/.020)))[1:]]),
        ("lower together", .32, [pair(goal, 0., press)]),
        ("separate", .3, [pair(goal, 0., L.SEPARATION)]),
        ("retreat", .55, [pair(goal, L.CARRY, L.SEPARATION), start]),
    ]
    previous = start
    for label, _, pairs in steps:
        for target in pairs:
            for q in np.linspace(previous, target, 2+int(np.max(abs(target-previous))/.015)):
                data.qpos[indices] = q.ravel()
                mujoco.mj_fwdPosition(model, data)
                if any(c.dist < 0 for c in data.contact):
                    raise MotionFailed(f"Arm or table collision predicted during {label}.")
            previous = target
    return steps


class Cooperative(Orchestrator):
    async def move_pair(self, pairs, speed, name):
        # Start both RUA jobs together. Neither arm advances past a waypoint alone.
        for pair in pairs:
            try:
                async with asyncio.TaskGroup() as group:
                    for robot, q in zip(self.rua.robots, pair, strict=True):
                        group.create_task(robot.move(q, speed=speed, accel=1.5, purpose=name))
            except BaseExceptionGroup as errors:
                await asyncio.gather(*(r.stop() for r in self.rua.robots), return_exceptions=True)
                raise MotionFailed(str(errors.exceptions[0])) from errors

    async def run(self):
        self.say("Two arms · yellow cube to green square")
        self.monitor.state["dual"] = True
        try:
            openings = await asyncio.gather(*(r.opening() for r in self.rua.robots))
            if any(abs(jaw) > .05 for jaw in openings):
                raise MotionFailed("Expected two closed hands.")
            self.say("Both hands read closed. Checking the shared workspace.")
            for _ in range(3):
                near = None
                if self.client:
                    async with asyncio.timeout(5):
                        views = decision.encode_views(await self.rua.image("planning"))
                    self.monitor.observation(views)
                    try:
                        choice = await decision.cooperate(self.client, views, openings)
                    except (APIError, TimeoutError, ValueError) as error:
                        self.say(f"OpenAI unavailable ({type(error).__name__})")
                        if self.require_agent:
                            raise MotionFailed("OpenAI mode requires a model decision.") from error
                        self.client = None
                        self.say("Using the local camera and planner for this run.")
                        continue
                    if not choice or choice.skill == "stop":
                        raise MotionFailed(choice.reason if choice else "No model decision.")
                    self.say(f"OpenAI chose {choice.skill} · {choice.reason}")
                    if choice.skill == "observe" or not choice.block or not choice.goal:
                        continue
                    if np.linalg.norm(table_point(choice.goal, 0)-L.GOAL) > L.VISION_TOLERANCE:
                        continue
                    near = table_point(choice.block, L.SIZE)
                block = find_block(await self.rua.image("overhead"), near)
                if block is not None:
                    break
            else:
                raise MotionFailed("Could not confirm the yellow cube and target.")
            start = np.array(await asyncio.gather(*(r.joints() for r in self.rua.robots)))
            path = await asyncio.to_thread(paired_path, start, np.array(block[:2]), np.array(L.GOAL))
            self.used.append("cooperative_lift")
            for name, speed, pairs in path:
                self.say("RUA · " + name)
                await self.move_pair(pairs, speed, name)
            final = find_block(await self.rua.image("overhead"))
            if final is None or np.max(abs(np.array(final[:2])-L.GOAL)) > L.CLOSE:
                raise MotionFailed("Camera could not confirm placement.")
            self.say("Camera sees the cube inside the target. Checking the lift score.")
            return True
        except (MotionFailed, ValueError, TimeoutError) as error:
            self.say(f"Stopped · {error}")
            return False
