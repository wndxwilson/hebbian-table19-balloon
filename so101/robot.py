"""The only file that talks to RUA. Same calls for the simulated and the real arm."""
import asyncio
import time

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

    def request_interrupt(self, reason, now=False):
        self.reason = reason
        self.interrupt.set()
        if now:
            self.halt.set()

    def clear_interrupts(self):
        self.interrupt.clear()
        self.halt.clear()

    async def _run(self, steps, purpose, protected):
        """Run a job. An interrupt brakes the arm and raises; a protected job only yields to a halt."""
        alarm = self.halt if protected else self.interrupt
        if alarm.is_set():
            raise Interrupted(self.reason)
        try:
            run = await self.arm.start_job(steps, purpose=purpose)
        except Exception as error:      # refused outright, for example because the arm has lost power
            raise MotionFailed(f"{purpose}: {error}") from error
        done, rang = asyncio.ensure_future(run.wait()), asyncio.ensure_future(alarm.wait())
        await asyncio.wait({done, rang}, return_when=asyncio.FIRST_COMPLETED)
        rang.cancel()
        if not done.done():
            await self.arm.stop()
            await done
            self.q = await self.joints()
            raise Interrupted(self.reason)
        return (await done).phase

    async def move(self, *path, speed=1.2, purpose="move", protected=False, jaws=None, accel=None):
        """Pass through joint configurations and settle at the last one, moving the jaws on the way if asked."""
        goal = lambda q: JobJointsGoal(joints=[float(x) for x in q])
        grip = None if jaws is None else float(jaws / GRIPPER_SPAN)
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

    async def gripper(self, radians, protected=True):
        """Open or close. Stopping short on a cup is expected, so the result is not an error."""
        await self._run([JobGripper(gripper_opening=float(np.clip(radians / GRIPPER_SPAN, 0, 1)), max_joint_speed=2.5)],
                        "gripper", protected)

    async def stop(self):
        await self.arm.stop()


def cloud_reader():
    """Create a Cloud client without joining a control session or enabling motors."""
    import json
    import os
    import subprocess

    url = "https://api.hebbianrobotics.com"
    token = os.getenv("RUA_API_TOKEN") or json.loads(subprocess.check_output(
        ["rua", "auth", "token", "--api-url", url], timeout=10))["access_token"]
    return RuaClient(url, bearer_token=token)


async def observe_arm(client):
    name = await client.resolve_arm_name()
    last = None
    while True:
        cursor = client.change_stamp()
        state = await client.state()
        arm = next(a for a in state.arms if a.arm == name)
        if arm.sampled_unix_nano is not None and arm.sampled_unix_nano != last:
            last = arm.sampled_unix_nano
            yield arm
        await asyncio.wait_for(client.wait_for_change(cursor), 10)


async def wrist_frames(client):
    names = [name for name in await client.camera_names() if "wrist" in name.lower()]
    if len(names) != 1:
        raise RuntimeError("Expected one wrist camera")
    while True:
        image = await client.camera_jpeg(names[0])
        if image.captured_at_unix_ns is not None and time.time_ns() - image.captured_at_unix_ns > 3_000_000_000:
            raise TimeoutError("Stale wrist frame")
        yield image.jpeg
