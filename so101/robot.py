"""The only file that talks to RUA. Same calls for the simulated and the real arm."""
import asyncio
import time
from contextlib import asynccontextmanager

import cv2
import numpy as np
from hebbian_rua.client.contract.server_api import (
    ArmMode, JobGripper, JobJointsGoal, JobMove, JobRunCompleted, JobWaypoint)
from hebbian_rua.client.rua_client import RuaClient

ARMS = {1: ("arm",), 2: ("left", "right")}       # how many arms -> their names in RUA
GRIPPER_SPAN = 1.5      # jaw radians between RUA's "0 closed" and "1 open"


class Interrupted(Exception):
    """Something more important came up: a stop, a new goal or a knocked cup."""


class MotionFailed(Exception):
    pass


class Rua:
    """One connection to the RUA server, and the arms it runs. Use with `async with`."""
    def __init__(self, arms=("arm",), camera_prefix="sim_"):
        self.names, self.prefix = arms, camera_prefix
        self.pictures = {}      # camera -> (request under way, request waiting)

    async def __aenter__(self):
        self.client = RuaClient()
        await self.client.__aenter__()
        await self.client.connect_to_robot("cup-pyramid", record=False)
        names = self.names if len(self.names) > 1 else [await self.client.resolve_arm_name()]
        self.robots = [Robot(self.client.arm(real), name) for real, name in zip(names, self.names)]
        await asyncio.gather(*(r.enable() for r in self.robots))
        return self

    async def __aexit__(self, *exc):
        try:
            await asyncio.gather(*(r.stop() for r in self.robots), return_exceptions=True)
            await self.client.disconnect_from_robot()
        finally:
            await self.client.__aexit__(*exc)

    async def image(self, camera):
        """A picture taken after this call. Callers share: at most one request per camera is under way and one
        waiting, because requests that pile up take seconds each."""
        running, waiting = self.pictures.get(camera, (None, None))
        if running and not running.done():
            if waiting is None:
                waiting = asyncio.create_task(self._fetch(camera, after=running))
                self.pictures[camera] = (running, waiting)
            task = waiting
        else:
            if waiting and not waiting.done():      # it has just started, perhaps before this call: wait for the next
                running, waiting = waiting, None
                self.pictures[camera] = (running, None)
                return await self.image(camera)
            task = asyncio.create_task(self._fetch(camera))
            self.pictures[camera] = (task, None)
        return await asyncio.shield(task)

    async def _fetch(self, camera, after=None):
        if after:
            await asyncio.wait({after})
        began = time.monotonic()
        for wait in (.1, .3, .6, 1, None):      # cameras hiccup: one late frame must not end the show
            try:
                jpeg = (await self.client.camera_jpeg(self.prefix + camera)).jpeg
                break
            except Exception:
                if wait is None:
                    raise
                await asyncio.sleep(wait)
        if time.monotonic() - began > 1:
            print(f"        (camera {camera} took {time.monotonic() - began:.1f}s)", flush=True)
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


class Robot:
    """One arm."""
    def __init__(self, arm, name="arm"):
        self.arm, self.name = arm, name
        self.interrupt = asyncio.Event()    # pause at the next safe moment: not halfway through a grip
        self.halt = asyncio.Event()         # stop this instant, whatever the arm is doing
        self.reason = ""
        self.q = None           # last commanded joints
        self.locked_opening: float | None = None   # RUA fraction, never radians

    async def enable(self):
        for _ in range(100):        # the arm reports its joints a moment after the server starts
            state = await self.arm.state()
            if state.sampled_unix_nano is not None and not state.interlocks:
                break
            await asyncio.sleep(.1)
        if state.mode != ArmMode.holding:
            result = await self.arm.enable()
            if not result.completed:
                raise MotionFailed(f"could not enable the {self.name} arm: {result.detail}")
        self.q = await self.joints()

    async def ready(self):
        return (await self.arm.state()).mode in (ArmMode.holding, ArmMode.moving)

    async def joints(self):
        return np.array((await self.arm.state()).measured_joints)

    async def opening(self):
        return (await self.arm.state()).gripper_opening * GRIPPER_SPAN

    async def gripper_feedback(self, *, running=False):
        """Read the supervised panel's sensors without enabling the arm."""
        async with asyncio.timeout(1):
            state = await self.arm.state()
        if state.interlocks or state.fault or state.active_trip:
            raise MotionFailed("Arm fault or interlock.")
        if not (state.mode == ArmMode.holding or running and state.mode == ArmMode.moving):
            raise MotionFailed("Enable the arm manually and wait for holding mode.")
        if not running and state.active_command is not None:
            raise MotionFailed("Another command is active.")
        stamp = state.sampled_unix_nano
        if stamp is None or not -250_000_000 <= time.time_ns() - int(stamp.root) <= 1_000_000_000:
            raise MotionFailed("Stale or missing feedback. Check the connection and clocks.")
        jaw = state.gripper_opening
        joints = np.asarray(state.measured_joints)
        if jaw is None or not 0 <= jaw <= 1 or joints.shape != (5,) or not np.isfinite(joints).all():
            raise MotionFailed("Invalid arm or gripper reading.")
        return int(stamp.root), jaw, joints, state.revision

    def request_interrupt(self, reason, now=False):
        self.reason = reason
        self.interrupt.set()
        if now:
            self.halt.set()

    def clear_interrupts(self):
        self.interrupt.clear()
        self.halt.clear()

    async def _run(self, steps, purpose, protected, **options):
        """Run a job. An interrupt brakes the arm and raises; a protected job only yields to a halt."""
        alarm = self.halt if protected else self.interrupt
        if alarm.is_set():
            raise Interrupted(self.reason)
        try:
            run = await self.arm.start_job(steps, purpose=purpose, **options)
        except Exception as error:      # refused outright, for example because the arm has lost power
            raise MotionFailed(f"{purpose}: {error}") from error
        done, rang = asyncio.ensure_future(run.wait()), asyncio.ensure_future(alarm.wait())
        try:
            await asyncio.wait({done, rang}, return_when=asyncio.FIRST_COMPLETED)
            if not done.done():
                await self.arm.stop()
                await done
                self.q = await self.joints()
                raise Interrupted(self.reason)
            return (await done).phase
        finally:
            rang.cancel()
            done.cancel()

    def _jaw_target(self, radians):
        if self.locked_opening is not None:
            return self.locked_opening
        return float(radians / GRIPPER_SPAN)

    async def move(self, *path, speed=1.2, purpose="move", protected=False, jaws=None, accel=None):
        """Pass through joint configurations and settle at the last one, moving the jaws on the way if asked."""
        goal = lambda q: JobJointsGoal(joints=[float(x) for x in q])
        grip = None if jaws is None else self._jaw_target(jaws)
        # RUA passes through a waypoint without stopping only if the path doesn't turn back on itself there
        steps, through, before = [], [], self.q
        for i, q in enumerate(path):
            into = np.asarray(q) - before
            onward = path[i + 1] - np.asarray(q) if i + 1 < len(path) else np.zeros(5)
            if into @ onward > .35 * np.linalg.norm(into) * np.linalg.norm(onward):
                through.append(JobWaypoint(at=goal(q)))
            else:
                steps.append(JobMove(goal=goal(q), waypoints=through, max_joint_speed=speed,
                                     max_joint_acceleration=accel, gripper_opening=grip))
                through = []
            before = np.asarray(q)
        phase = await self._run(steps, purpose, protected)
        if not isinstance(phase, JobRunCompleted):
            raise MotionFailed(f"{purpose}: {getattr(phase, 'failure', phase)}")
        self.q = np.array(path[-1])

    async def settle(self, q, speed=0.5, purpose="correct sag"):
        """The arm droops a few mm under its own weight: read where it is and push back by the error."""
        error = np.clip(np.asarray(q) - await self.joints(), -.04, .04)
        if np.abs(error[:4]).max() > 0.004:
            await self.move(np.asarray(q) + error, speed=speed, purpose=purpose, protected=True)

    async def gripper(self, radians, protected=True, *, speed=2.5, revision=None):
        """Open or close. Stopping short on a cup is expected, so the result is not an error."""
        step = JobGripper(gripper_opening=float(np.clip(self._jaw_target(radians), 0, 1)), max_joint_speed=speed)
        options = {} if revision is None else {"expected_revision": revision}
        phase = await self._run([step], "gripper", protected, **options)
        if revision is not None and not isinstance(phase, JobRunCompleted):
            raise MotionFailed("Gripper job did not complete.")

    async def stop(self):
        return await self.arm.stop()


def cloud_reader(robot_id=None):
    """Create a Cloud client without joining a control session or enabling motors."""
    import json
    import os
    import subprocess

    url = "https://api.hebbianrobotics.com"
    token = os.getenv("RUA_API_TOKEN") or json.loads(subprocess.check_output(
        ["rua", "auth", "token", "--api-url", url], timeout=10))["access_token"]
    return RuaClient(url, robot=robot_id, bearer_token=token)


@asynccontextmanager
async def live_gripper(robot_id):
    """Join a recorded session only on the named robot. A person owns motor power."""
    async with cloud_reader(robot_id) as client, client.session("wall-gripper", record=True) as session:
        if not session.recording or session.robot_id != robot_id:
            raise MotionFailed("Expected a recorded session on the selected robot ID.")
        robot = Robot(client.arm(await client.resolve_arm_name()))
        await robot.gripper_feedback()
        try:
            yield robot
        finally:
            async with asyncio.timeout(3):
                if not (await robot.stop()).completed:
                    raise MotionFailed("Stop unconfirmed. Use the power switch.")


async def observe_arm(client):
    names = [arm.arm for arm in (await client.state()).arms]
    name = "left" if "left" in names else names[0]
    last = None
    while True:
        cursor = client.change_stamp()
        state = await client.state()
        arm = next(a for a in state.arms if a.arm == name)
        if arm.sampled_unix_nano is not None and arm.sampled_unix_nano != last:
            last = arm.sampled_unix_nano
            yield arm
        await asyncio.wait_for(client.wait_for_change(cursor), 10)


async def camera_names(client):
    return await client.camera_names()


async def camera_frame(client, name):
    """Read one recent frame without entering a motor control session."""
    image = await client.camera_jpeg(name)
    stamp = image.captured_at_unix_ns
    if stamp is None or abs(time.time_ns() - stamp) > 3_000_000_000:
        raise TimeoutError("Stale camera frame")
    return image.jpeg, stamp / 1_000_000_000
