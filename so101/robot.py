"""The only file that talks to RUA. Same calls for the simulated and the real arm."""
import asyncio
import hashlib
import os
import re
import sys
import time
import tomllib
from contextlib import asynccontextmanager
from pathlib import Path

import cv2
import numpy as np
from hebbian_rua.client.contract.server_api import (
    ArmMode, Job, JobGripper, JobJointsGoal, JobMove, JobRunCompleted, JobStep, JobWaypoint)
from hebbian_rua.client.rua_client import RuaClient

ARMS = {1: ("arm",), 2: ("left", "right")}       # how many arms -> their names in RUA
GRIPPER_SPAN = 1.5      # jaw radians between RUA's "0 closed" and "1 open"


class Interrupted(Exception):
    """Something more important came up: a stop, a new goal or a knocked cup."""


class MotionFailed(Exception):
    pass


def arm_issue(state):
    """Keep RUA's diagnostic text even if joint telemetry has stopped."""
    parts = []
    recovery = getattr(state, "recovery_issue", None)
    if recovery:
        motors = ", ".join(str(m.root) for m in recovery.motors_without_torque)
        parts.append((recovery.detail or "Recovery required") + (f" (motors {motors})" if motors else ""))
    if state.fault:
        parts.append(state.fault)
    if state.active_trip:
        parts.append("Protective trip · " + state.active_trip)
    for lock in state.interlocks:
        parts.append(getattr(lock, "kind", "interlocked").replace("_", " ").capitalize())
    return " · ".join(parts)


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
    def __init__(self, arm, name="arm", *, stop_handle=None, sync_feedback=False):
        self.arm, self.name = arm, name
        self.stop_handle = stop_handle
        self.sync_feedback = sync_feedback
        self.interrupt = asyncio.Event()    # pause at the next safe moment: not halfway through a grip
        self.halt = asyncio.Event()         # stop this instant, whatever the arm is doing
        self.reason = ""
        self.session_stop = None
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
        return self._validate_feedback(state, running)

    @staticmethod
    def _validate_feedback(state, running):
        if issue := arm_issue(state):
            raise MotionFailed(f"RUA · {state.mode.value} · {issue}")
        if not (state.mode == ArmMode.holding or running and state.mode == ArmMode.moving):
            raise MotionFailed(f"RUA reports {state.mode.value}. Expected holding mode.")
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

    async def _wait_for_hold(self, result, purpose, revision):
        """Job completion and the live arm sample arrive on different streams."""
        if not result.steps or len(result.steps[-1]) != 1:
            raise MotionFailed(f"{purpose}: missing final command record.")
        record = result.steps[-1][0].record
        finished = int(record.phase.completion.finished_unix_nano)
        mode = "no feedback"
        try:
            async with asyncio.timeout(2):
                while True:
                    state = await self.arm.state()
                    if self.halt.is_set():
                        raise Interrupted(self.reason)
                    stamp, _, _, current = self._validate_feedback(state, running=True)
                    mode = state.mode.value
                    if current != revision:
                        raise MotionFailed(f"{purpose}: arm interlocks changed.")
                    if state.active_command and state.active_command.command_id != record.command_id:
                        raise MotionFailed(f"{purpose}: another command is active.")
                    if stamp > finished and state.mode == ArmMode.holding and not state.active_command:
                        if state.last_command and state.last_command.command_id != record.command_id:
                            raise MotionFailed(f"{purpose}: unexpected command after motion.")
                        return
                    await asyncio.sleep(.03)
        except TimeoutError as error:
            raise MotionFailed(f"{purpose}: no fresh holding sample within 2 s (last mode: {mode}).") from error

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
                await self.stop()
                await done
                self.q = await self.joints()
                raise Interrupted(self.reason)
            result = await done
            if self.sync_feedback and "expected_revision" in options and isinstance(result.phase, JobRunCompleted):
                await self._wait_for_hold(result, purpose, options["expected_revision"])
            return result.phase
        finally:
            rang.cancel()
            done.cancel()

    def _jaw_target(self, radians):
        if self.locked_opening is not None:
            return self.locked_opening
        return float(radians / GRIPPER_SPAN)

    async def move(self, *path, speed=1.2, purpose="move", protected=False, jaws=None, accel=None, revision=None):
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
        options = {} if revision is None else {"expected_revision": revision}
        phase = await self._run(steps, purpose, protected, **options)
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
        # A lost wrist camera must never become a requirement for stopping.
        return await (self.stop_handle or self.arm).stop()

    async def end_session(self):
        """The Stop button and session cleanup share one in-flight stop."""
        if self.session_stop is None:
            self.session_stop = asyncio.create_task(self._checked_stop())
        await asyncio.shield(self.session_stop)

    async def _checked_stop(self):
        try:
            async with asyncio.timeout(3):
                if (await self.stop()).completed:
                    return
        except Exception as error:
            raise MotionFailed(f"RUA stop unconfirmed for {self.name}.") from error
        raise MotionFailed(f"RUA did not confirm Stop for {self.name}.")


def cloud_reader(robot_id=None):
    """Create a Cloud client without joining a control session or enabling motors."""
    import json
    import os
    import subprocess

    url = "https://api.hebbianrobotics.com"
    token = os.getenv("RUA_API_TOKEN") or json.loads(subprocess.check_output(
        ["rua", "auth", "token", "--api-url", url], timeout=10))["access_token"]
    return RuaClient(url, robot=robot_id, bearer_token=token)


async def stop_arm(robot_id):
    """Send Stop even when the dashboard has no current motion session."""
    async with asyncio.timeout(3):
        async with await asyncio.to_thread(cloud_reader, robot_id) as client:
            arm = client.arm(await client.resolve_arm_name())
            await Robot(arm)._checked_stop()


@asynccontextmanager
async def live_gripper(robot_id, *, wrist=None, push=False, home=False):
    """Join a recorded session only on the named robot. A person owns motor power."""
    label = "arm1-home" if home else "arm1-push" if push else "arm1-pick" if wrist else "wall-gripper"
    async with await asyncio.to_thread(cloud_reader, robot_id) as client, client.session(label, record=True) as session:
        if not session.recording or session.robot_id != robot_id:
            raise MotionFailed("Expected a recorded session on the selected robot ID.")
        if wrist and wrist not in await client.camera_names():
            raise MotionFailed("Arm 1 wrist camera unavailable.")
        name = await client.resolve_arm_name()
        robot = Robot(client.arm(name, required_cameras=(wrist,) if wrist else ()),
                      stop_handle=client.arm(name), sync_feedback=bool(wrist))
        await robot.gripper_feedback()
        try:
            yield robot
        finally:
            await robot.end_session()


async def observe_arm(client):
    names = [arm.arm for arm in (await client.state()).arms]
    name = "left" if "left" in names else names[0]
    last = None
    while True:
        cursor = client.change_stamp()
        state = await client.state()
        arm = next(a for a in state.arms if a.arm == name)
        status = (arm.sampled_unix_nano, arm.mode, arm.revision, arm_issue(arm), arm.active_command is not None)
        if status != last:
            last = status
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


def local_setup(settings):
    default = Path.home() / ("Library/Application Support" if sys.platform == "darwin" else ".config")
    root = Path(os.getenv("SO101_SETUP_DIRECTORY", default / "so101-setup")).expanduser()
    folder = root / "arms" / settings["serial"]
    return root, all((folder / name).is_file() for name in ("setup.toml", "calibration.json"))


def local_client(settings):
    # The loopback server has no bearer token. An empty token is rejected by the SDK.
    return RuaClient(f"http://127.0.0.1:{settings['port']}")


async def stop_local_arm(settings):
    """Use the local controller even if camera or calibration checks are unavailable."""
    async with asyncio.timeout(3), local_client(settings) as client:
        arm = client.arm(await client.resolve_arm_name())
        if not (await arm.stop()).completed:
            raise MotionFailed("Arm 2 controller did not confirm Stop.")


@asynccontextmanager
async def sequence_client(settings, number, purpose=None):
    """Use the registered local adapter or the pinned single-arm Cloud robot."""
    if number == 1:
        robot_id = settings["physical"]["robot_id"]
        client = await asyncio.to_thread(cloud_reader, robot_id)
    elif number == 2:
        client = local_client(settings["local_arm2"])
    else:
        raise MotionFailed("Unknown arm.")
    async with client:
        if purpose is None:
            yield client
            return
        async with client.session(f"arm{number}-{purpose}", record=number == 1) as session:
            if number == 1 and (session.robot_id != robot_id or not session.recording):
                raise MotionFailed("Expected a recorded session on the selected Cloud robot.")
            yield client


async def set_recording(settings, number, *, release, calibration):
    """Change torque in place. Never invoke the default return-home disable."""
    if sequence_calibration(settings, number)["id"] != calibration:
        raise MotionFailed(f"Arm {number} configuration changed. Refresh the recorder.")
    expected, target = ((ArmMode.holding, ArmMode.disabled) if release
                        else (ArmMode.disabled, ArmMode.holding))
    async with asyncio.timeout(6), sequence_client(settings, number, "hand-teach") as client:
        arms = (await client.state()).arms
        if len(arms) != 1:
            raise MotionFailed(f"Expected only Arm {number} on its server.")
        before = arms[0]
        if (before.mode != expected or before.active_command or arm_issue(before)
                or before.sampled_unix_nano is None
                or abs(time.time_ns()-int(before.sampled_unix_nano.root)) > 500_000_000):
            raise MotionFailed(f"Arm {number} state changed. Check the live motor status.")
        arm = client.arm(before.arm)
        if release:
            result = await arm.disable(immediately=True, expected_revision=before.revision)
        else:
            result = await arm.enable(expected_revision=before.revision)
        if not result.completed:
            raise MotionFailed(f"Arm {number} power change refused · {result.detail}")
        for _ in range(20):
            after = await arm.state()
            if (after.mode == target and not after.active_command and not arm_issue(after)
                    and after.sampled_unix_nano is not None
                    and int(after.sampled_unix_nano.root) > int(before.sampled_unix_nano.root)):
                return
            await asyncio.sleep(.05)
        raise MotionFailed(f"Arm {number} torque change unconfirmed. Keep supporting it.")


def local_calibration(settings):
    root, registered = local_setup(settings)
    if not registered:
        raise MotionFailed("Save Arm 2 calibration first.")
    folder = root / "arms" / settings["serial"]
    raw = (folder / "setup.toml").read_bytes()
    setup = tomllib.loads(raw.decode())
    if setup["serial"] != settings["serial"] or setup["model_variant"] != "soft-gripper-camera":
        raise MotionFailed("Arm 2 setup does not match the configured adapter and gripper.")
    grip = setup["gripper"]
    closed, opened = grip["closed_position_radians"], grip["open_position_radians"]
    if not np.isfinite([closed, opened]).all() or opened <= closed:
        raise MotionFailed("Check Arm 2 gripper calibration.")
    identity = hashlib.sha256(raw + (folder / "calibration.json").read_bytes()).hexdigest()
    return dict(id=identity, closed=closed, span=opened-closed)


def sequence_calibration(settings, number):
    if number == 1:
        return dict(id=settings["physical"]["robot_id"], closed=0., span=GRIPPER_SPAN)
    if number == 2:
        return local_calibration(settings["local_arm2"])
    raise MotionFailed("Unknown arm.")


async def recorder_limits(settings, number):
    """Read the calibrated bounds from a compile-only artifact. Never claim control."""
    async with sequence_client(settings, number) as client:
        name = await client.resolve_arm_name()
        op = JobGripper(gripper_opening=0.5, max_joint_speed=.2)
        result = await client.compile_job(Job(steps=[JobStep(arms={name: op})]))
        if result.kind != "compiled":
            raise MotionFailed(f"Arm {number} limits unavailable.")
        return np.degrees([limit.root for limit in result.artifact.targets[name].joint_limits]).tolist()


def sequence_diagnostic(steps, diagnostic):
    i = diagnostic.step
    detail = diagnostic.detail
    if i is None or not 0 <= i < len(steps):
        return f"Arm {steps[0].arm} · {detail}"
    step = steps[i]
    match = re.fullmatch(r"Joint (\d+) target is outside \[([^,]+),\s*([^\]]+)\]", detail)
    if match and step.joints is not None and int(match[1]) < len(step.joints):
        j = int(match[1])
        joint = ("Pan", "Lift", "Elbow", "Wrist flex", "Roll")[j]
        try:
            lo, hi = np.degrees([float(match[2]), float(match[3])])
            detail = f"{joint} {np.degrees(step.joints[j]):.4f}° outside {lo:.4f}° to {hi:.4f}°"
        except ValueError:
            pass
    return f"Step {step.row} · Arm {step.arm} · {detail}"


async def compile_sequence(client, name, steps):
    """Check all targets against the controller before executing any step."""
    actions = []
    for step in steps:
        if step.kind == "move":
            actions.append(JobMove(goal=JobJointsGoal(joints=step.joints.tolist()),
                                   max_joint_speed=.18, max_joint_acceleration=.4))
        else:
            actions.append(JobGripper(gripper_opening=step.fraction, max_joint_speed=.2))
    result = await client.compile_job(Job(steps=[JobStep(arms={name: op}) for op in actions]))
    if result.kind != "compiled":
        reasons = [sequence_diagnostic(steps, d) for d in result.diagnostics]
        raise MotionFailed(" | ".join(reasons) or f"Arm {steps[0].arm} · RUA rejected the sequence without details.")
    target = result.artifact.targets[name]
    limits = np.array([limit.root for limit in target.joint_limits])
    if not target.has_gripper or limits.shape != (5, 2):
        raise MotionFailed("Expected a five-joint arm with gripper.")
    for step in steps:
        q = step.joints
        if q is not None and not np.all((limits[:, 0] <= q) & (q <= limits[:, 1])):
            raise MotionFailed(f"Step {step.row} · Arm {step.arm} outside calibrated limits.")
    return target.configuration_identity


@asynccontextmanager
async def sequence_arm(settings, number, steps, *, execute=False):
    async with sequence_client(settings, number, "sequence" if execute else None) as client:
        arms = (await client.state()).arms
        if len(arms) != 1:
            raise MotionFailed(f"Expected only Arm {number} on its server.")
        name = arms[0].arm
        identity = await compile_sequence(client, name, steps)
        robot = Robot(client.arm(name), f"Arm {number}", sync_feedback=True)
        try:
            yield robot, identity
        finally:
            if execute:
                await robot.end_session()


async def local_feedback(settings, on_sample=None):
    """Monitor a separately started, loopback-only Arm 2 server without claiming control."""
    while True:
        _, registered = local_setup(settings)
        if not registered:
            yield "Arm 2 needs calibration"
        else:
            try:
                async with local_client(settings) as client:
                    calibration = local_calibration(settings) if on_sample else None
                    while True:
                        async with asyncio.timeout(2):
                            state = await client.state()
                        if len(state.arms) != 1:
                            yield "Unexpected local arm count"
                            break
                        arm = state.arms[0]
                        stamp = arm.sampled_unix_nano
                        fresh = stamp and abs(time.time_ns()-int(stamp.root)) < 1_000_000_000
                        if on_sample and fresh:
                            on_sample(arm, calibration)
                        yield arm_issue(arm) or (arm.mode.value.capitalize() if fresh else "Stale Arm 2 feedback")
                        await asyncio.sleep(.2)
            except Exception:
                yield "Arm 2 server offline"
        await asyncio.sleep(2)


def serve_arm2():
    """Explicit operator launch only. No enable or motion request."""
    import tomllib
    repo = Path(__file__).resolve().parents[1]
    with (repo / "config.toml").open("rb") as config:
        settings = tomllib.load(config)["local_arm2"]
    root, registered = local_setup(settings)
    if not registered:
        raise SystemExit(f"Missing setup for adapter {settings['serial']}. Run pixi run calibrate-arm2 first.")
    rua = repo / "third_party/rua"
    binary = rua / "target/release/hebbian-rua-server"
    port = settings["port"]
    os.chdir(rua)
    os.execv(binary, [str(binary), "serve", "--local-only-no-remote-cameras",
                      "--so101-config-directory", str(root), "--so101-serial", settings["serial"],
                      "--http-address", f"127.0.0.1:{port}", "--media-address", f"127.0.0.1:{port+1000}"])
