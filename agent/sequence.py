"""Ordered playback across Arm 1 and Arm 2. Each step controls either the five joints or the gripper."""
import asyncio
import math
from contextlib import AsyncExitStack
from typing import NamedTuple

import mujoco
import numpy as np

from so101.ik import JOINTS
from so101.model import arm_model
from so101.robot import GRIPPER_SPAN, MotionFailed, sequence_calibration, sequence_arm
from website import server
from . import layout as L

SETTINGS = server.SETTINGS


class Step(NamedTuple):
    arm: int
    kind: str
    row: int
    joints: np.ndarray | None = None
    fraction: float | None = None
    together: bool = False
    stage: int = 0
    pause: float = 0


def parse_steps(rows, calibrations):
    if not isinstance(rows, list) or not 1 <= len(rows) <= 64:
        raise ValueError("Choose 1 to 64 steps.")
    steps = []
    previous_stage = 0
    used = set()
    for i, row in enumerate(rows, 1):
        if not isinstance(row, dict):
            raise ValueError("Refresh the recorder to load separate move and gripper steps.")
        number = row.get("arm")
        if type(number) is not int or number not in calibrations:
            raise ValueError(f"Choose Arm 1 or 2 for step {i}.")
        span = calibrations[number]["span"]
        stage = row.get("stage", i)
        if type(stage) is not int or stage < 1 or stage > 64 or stage < previous_stage:
            raise ValueError(f"Step {i} has an invalid sequence number.")
        if stage != previous_stage:
            used.clear()
        if number in used:
            raise ValueError(f"Step {stage} has two actions for Arm {number}.")
        used.add(number)
        previous_stage = stage
        pause = row.get("pauseAfter", 0)
        if type(pause) not in (int, float) or not math.isfinite(pause) or not 0 <= pause <= 300:
            raise ValueError(f"Step {stage} pause must be 0 to 300 seconds.")
        kind = row.get("kind")
        if kind == "move" and set(row) - {"stage", "pauseAfter"} in ({"arm", "kind", "joints"}, {"arm", "kind", "joints", "together"}):
            if type(row.get("together", False)) is not bool:
                raise ValueError(f"Step {i} has an invalid Together setting.")
            q = row["joints"]
            if (not isinstance(q, list) or len(q) != 5 or
                    any(type(x) not in (int, float) or not -360 <= x <= 360 for x in q)):
                raise ValueError(f"Step {i} needs five joint angles.")
            steps.append(Step(number, kind, i, joints=np.radians(q), together=row.get("together", False), stage=stage, pause=pause))
        elif kind in ("open", "close") and set(row) - {"stage", "pauseAfter"} == {"arm", "kind", "angle"}:
            angle = row["angle"]
            if type(angle) not in (int, float) or not 0 <= angle <= math.degrees(span):
                raise ValueError(f"Step {i} opening must be 0 to {math.degrees(span):.1f}°.")
            steps.append(Step(number, kind, i, fraction=math.radians(angle) / span, stage=stage, pause=pause))
        else:
            raise ValueError(f"Step {i} must be a move, open or close action.")
    for i, step in enumerate(steps):
        if step.together and (i+1 >= len(steps) or steps[i+1].kind != "move"
                              or steps[i+1].arm == step.arm or steps[i+1].together):
            raise ValueError(f"Step {step.row} needs the next move on the other arm.")
    return steps


class Sequence:
    def __init__(self, say, data):
        self.say = say
        self.robot = None
        rows = data.get("steps")
        if not isinstance(rows, list) or not 1 <= len(rows) <= 64:
            raise ValueError("Choose 1 to 64 steps.")
        self.cal = {}
        ids = data.get("calibrations")
        if not isinstance(ids, dict):
            raise ValueError("Refresh the recorder to load arm-specific steps.")
        for row in rows:
            number = row.get("arm") if isinstance(row, dict) else None
            if type(number) is not int or number not in (1, 2):
                raise ValueError("Choose Arm 1 or 2 for every step.")
            if number not in self.cal:
                cal = sequence_calibration(SETTINGS, number)
                if ids.get(str(number)) != cal["id"]:
                    raise ValueError(f"Arm {number} changed. Record its steps again.")
                self.cal[number] = cal
        self.steps = parse_steps(rows, self.cal)
        self.groups = {n: [s for s in self.steps if s.arm == n] for n in self.cal}
        self.robots = {}

    def check(self, cal, q, opening, steps):
        """Interpolate only the joints that change in each step."""
        if not hasattr(self, "model"):
            self.model = arm_model([("table", L.TABLE_CENTRE, L.TABLE_HALF)])
        model = self.model
        d = mujoco.MjData(model)
        indices = [model.joint(j).qposadr[0] for j in JOINTS]
        jaw = model.joint("gripper")
        start = np.r_[q, cal["closed"] + opening * cal["span"]]
        for step in steps:
            end = start.copy()
            if step.kind == "move":
                end[:5] = step.joints
            else:
                end[5] = cal["closed"] + step.fraction * cal["span"]
            count = max(2, 1 + math.ceil(max(abs(end-start))/.025))
            for sample in np.linspace(start, end, count):
                d.qpos[indices] = sample[:5]
                d.qpos[jaw.qposadr[0]] = sample[5]
                mujoco.mj_fwdPosition(model, d)
                if any(c.dist < 0 for c in d.contact):
                    raise MotionFailed(f"Step {step.row} · Arm {step.arm} · {step.kind} intersects the table or arm.")
            start = end

    async def plan(self):
        self.say(f"Checking {len(self.steps)} ordered steps.")
        self.starts = {}
        for n, steps in self.groups.items():
            async with sequence_arm(SETTINGS, n, steps) as (robot, identity):
                _, jaw, q, _ = await robot.gripper_feedback()
                self.starts[n] = (q, jaw, identity)
            for step in steps:
                if step.kind == "open":
                    try:
                        await asyncio.to_thread(self.check, self.cal[n], q, jaw, [step])
                    except MotionFailed:
                        # Find the widest opening whose entire jaw path stays clear.
                        await asyncio.to_thread(self.check, self.cal[n], q, jaw,
                                                [step._replace(fraction=jaw)])
                        low, high = jaw, step.fraction
                        if high <= low:
                            raise
                        for _ in range(12):
                            middle = (low + high) / 2
                            try:
                                await asyncio.to_thread(self.check, self.cal[n], q, jaw,
                                                        [step._replace(fraction=middle)])
                                low = middle
                            except MotionFailed:
                                high = middle
                        if low - jaw < math.radians(1) / self.cal[n]["span"]:
                            raise MotionFailed(f"Step {step.row} · Arm {n} cannot open further from this pose.")
                        safe = max(jaw, low - math.radians(.3) / self.cal[n]["span"])
                        adjusted = step._replace(fraction=safe)
                        self.steps[step.row - 1] = adjusted
                        self.groups[n][self.groups[n].index(step)] = adjusted
                        step = adjusted
                        self.say(f"Step {step.row} · Arm {n} open clamped to "
                                 f"{math.degrees(safe*self.cal[n]['span']):.1f}°.")
                await asyncio.to_thread(self.check, self.cal[n], q, jaw, [step])
                if step.kind == "move":
                    q = step.joints
                else:
                    jaw = step.fraction

    async def execute(self):
        openings, last_close = {}, {}
        async with AsyncExitStack() as stack:
            for n, steps in self.groups.items():
                robot, identity = await stack.enter_async_context(sequence_arm(SETTINGS, n, steps, execute=True))
                self.robots[n] = self.robot = robot
                robot.q, openings[n], planned = self.starts[n]
                if identity != planned or self.cal[n] != sequence_calibration(SETTINGS, n):
                    raise MotionFailed(f"Arm {n} configuration changed.")
            async def perform(step, feedback):
                n = step.arm
                robot = self.robots[n]
                jaw, q, revision = feedback[n]
                cal = self.cal[n]
                await asyncio.to_thread(self.check, cal, q, jaw, [step])
                label = f"Step {step.row}/{len(self.steps)} · Arm {n} · {step.kind}"
                if step.kind == "move":
                    self.say(label)
                    if max(abs(q-step.joints)) > .003:
                        await robot.move(step.joints, speed=.18, accel=.4, revision=revision, purpose=label)
                    _, measured, actual, _ = await robot.gripper_feedback()
                    if max(abs(actual-step.joints)) > .04 or abs(jaw-measured) > .025:
                        raise MotionFailed(f"Step {step.row} · pose or grip changed during travel.")
                    robot.q = step.joints
                else:
                    fraction = step.fraction
                    self.say(f"{label} to {math.degrees(fraction*cal['span']):.1f}°")
                    if step.kind == "close" and last_close.get(n) == fraction:
                        self.say(f"Arm {n} · retaining the previous grip.")
                        return
                    if abs(jaw-fraction) > .005:
                        await robot.gripper(fraction*GRIPPER_SPAN, speed=.2, revision=revision)
                    _, measured, actual, _ = await robot.gripper_feedback()
                    if max(abs(actual-q)) > .04:
                        raise MotionFailed(f"Step {step.row} · arm moved during gripper command.")
                    if abs(measured-fraction) > .025:
                        if step.kind != "close" or not fraction+.025 < measured < jaw-.01:
                            raise MotionFailed(f"Step {step.row} · gripper did not reach the requested opening.")
                        self.say("Jaws stopped short on closing. Possible contact, grip unverified.")
                    last_close[n] = fraction if step.kind == "close" else None
                openings[n] = measured
                self.say(f"Step {step.row} reached · Arm {n} opening {math.degrees(measured*cal['span']):.1f}°.")

            i = 0
            while i < len(self.steps):
                step = self.steps[i]
                pair = self.steps[i:i+2] if (i+1 < len(self.steps) and
                    (self.steps[i+1].stage == step.stage or step.together)) else [step]
                feedback = {}
                # Check both arms before launching a pair.
                for number, other in self.robots.items():
                    _, grip, joints, rev = await other.gripper_feedback()
                    if max(abs(joints-other.q)) > .04 or abs(grip-openings[number]) > .025:
                        raise MotionFailed(f"Arm {number} moved or the grip changed.")
                    feedback[number] = (grip, joints, rev)
                for item in pair:
                    jaw, q, _ = feedback[item.arm]
                    await asyncio.to_thread(self.check, self.cal[item.arm], q, jaw, [item])
                self.robot = self.robots[step.arm]
                if len(pair) == 2:
                    self.say(f"Step {step.stage} · Arms 1 and 2 acting together.")
                    async with asyncio.TaskGroup() as tasks:
                        for item in pair:
                            tasks.create_task(perform(item, feedback))
                else:
                    await perform(step, feedback)
                delay = max(item.pause for item in pair)
                if delay and i + len(pair) < len(self.steps):
                    self.say(f"Step {step.stage} · waiting {delay:g} seconds.")
                    await asyncio.sleep(delay)
                i += len(pair)
        self.robot = None
        self.say("Sequence finished. Check the camera views for placement.")
