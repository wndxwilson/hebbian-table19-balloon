"""One local control panel. Only this launcher exposes motion endpoints."""
import asyncio
import json
import math
import os
import secrets
import signal
import sys
import threading
import time
import webbrowser
from http.server import ThreadingHTTPServer
from pathlib import Path

from website import server
from so101.ik import JOINTS
from so101.robot import MotionFailed, stop_arm, stop_local_arm, set_recording, recorder_limits
from so101.model import pose_points
from .physical import Home, Pick, ROBOT, WRIST, WristCheck, observation
from .sequence import Sequence
from . import layout as L

BASE = Path(__file__).parent
HOST = "127.0.0.1:8191"
MOTORS = [*JOINTS, "gripper"]
DEFAULTS = {k: server.SETTINGS[k] for k in ("cube", "wall", "goal", "home_degrees", "robot", "failure", "collaboration")}
SEQUENCES = BASE.parent / "sequences"


def sequence_file(slot):
    if type(slot) is not int or slot not in (1, 2, 3, 4):
        raise ValueError("Choose Sequence 1 to 4.")
    return SEQUENCES / ({1: "fail-push.json", 2: "pick-and-place.json"}
                        .get(slot, f"sequence-{slot}.json"))


def saved_sequence(action, data):
    path = sequence_file(data.get("slot"))
    if action == "sequence-load":
        old = SEQUENCES / f"sequence-{data['slot']}.json"
        source = path if path.is_file() else old if data["slot"] in (1, 2) and old.is_file() else None
        return dict(file=str(path), saved=json.loads(source.read_text()) if source else None)
    if action == "sequence-reset":
        path.unlink(missing_ok=True)
        if data["slot"] in (1, 2):
            (SEQUENCES / f"sequence-{data['slot']}.json").unlink(missing_ok=True)
        return dict(file=str(path), saved=None)
    saved = data.get("saved")
    if not isinstance(saved, dict) or set(saved) != {"steps", "bindings", "currentStep"}:
        raise ValueError("Invalid sequence file.")
    rows, bindings, current = saved["steps"], saved["bindings"], saved["currentStep"]
    if (not isinstance(rows, list) or len(rows) > 64 or
            not isinstance(bindings, dict) or set(bindings) - {"1", "2"} or
            any(not isinstance(v, str) or len(v) > 128 for v in bindings.values()) or
            type(current) is not int or not 1 <= current <= 64):
        raise ValueError("Invalid sequence file.")
    for row in rows:
        if (not isinstance(row, dict) or
                set(row) - {"arm", "kind", "joints", "angle", "stage", "pauseAfter", "together"} or
                type(row.get("arm")) is not int or row["arm"] not in (1, 2)):
            raise ValueError("Invalid recorded action.")
    SEQUENCES.mkdir(exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(saved, indent=2) + "\n")
    os.replace(temporary, path)
    return dict(file=str(path), saved=saved)


def simulation_settings(fields):
    if not isinstance(fields, dict) or set(fields) != set(DEFAULTS):
        raise ValueError("Invalid scene settings.")
    for name, source in DEFAULTS.items():
        values = fields[name]
        if not isinstance(values, dict) or set(values) != set(source) | ({"arm"} if name == "failure" else set()):
            raise ValueError("Invalid settings for " + name)
        for key, value in values.items():
            if key == "motor":
                if value not in MOTORS:
                    raise ValueError("Unknown motor.")
            elif key in ("arm", "active_arm"):
                if type(value) is not int or value not in (1, 2):
                    raise ValueError("Choose Arm 1 or 2.")
            elif type(value) not in (float, int) or not math.isfinite(value) or abs(value) > 1000:
                raise ValueError("Invalid " + key)
    return json.dumps(fields)


class Control:
    def __init__(self):
        self.mode = "idle"
        self.locked = False
        self.local_locked = False
        self.events = []
        self.task = self.process = self.pick = None
        self.start_key = secrets.token_urlsafe()
        self.owner = self.confirm = None
        self.beat = self.expires = 0
        self.stopping = False
        self.stop_task = None
        self.last_views = None
        self.home = None

    def say(self, text):
        self.events.append([time.time(), text])
        self.events = self.events[-60:]
        print(text, flush=True)

    def clear(self):
        if isinstance(self.pick, Pick):
            self.last_views = self.pick.last_views
        self.pick = self.confirm = self.owner = None
        self.mode = "idle"
        self.start_key = secrets.token_urlsafe()

    async def simulation(self, data):
        args = [sys.executable, "-m", "agent", "--viewer" if data.get("window") else "--no-viewer"]
        dual = data.get("dual") is True
        if data.get("failed") and not dual:
            args.append("--failed")
        env = dict(os.environ, TABLE19_SIM_SETTINGS=simulation_settings(data["settings"]))
        env["TABLE19_DUAL"] = "1" if dual else "0"
        for key in ("RUA_ROBOT", "RUA_API_URL", "RUA_API_TOKEN"):
            env.pop(key, None)
        self.say("Starting two-arm MuJoCo lift without a wall." if dual else "Starting MuJoCo and local RUA.")
        self.process = await asyncio.create_subprocess_exec(*args, env=env, start_new_session=True)
        code = await self.process.wait()
        self.process = None
        self.say("Simulation stopped." if self.stopping else
                 "Simulation complete." if code == 0 else "Simulation ended without success. Check the activity log and terminal.")

    async def run(self, data):
        try:
            if self.mode == "power":
                release = data["release"]
                n = data["arm"]
                await set_recording(server.SETTINGS, n, release=release, calibration=data["calibration"])
                self.say(f"Recording · Arm {n} torque off. Support the arm and move it by hand." if release
                         else f"Playback ready · Arm {n} holding the current pose.")
                return
            if self.mode == "sim":
                await self.simulation(data)
                return
            if self.mode == "planning":
                try:
                    async with asyncio.timeout(45):
                        await self.pick.plan()
                except TimeoutError as error:
                    raise MotionFailed("Planning timed out. No motion sent.") from error
                if isinstance(self.pick, (WristCheck, Home)):
                    self.confirm = secrets.token_urlsafe()
                    self.expires = time.monotonic() + 20
                    self.mode = "review"
                    return
                if self.stopping or time.monotonic() - self.beat > 1.5:
                    raise MotionFailed("Operator tab disconnected before motion.")
                self.mode = "moving"
            if isinstance(self.pick, Sequence):
                limit = 60 * len(self.pick.steps)
            elif isinstance(self.pick, (Home, WristCheck)):
                limit = 45 if isinstance(self.pick, Home) else 15
            else:
                limit = 180 if self.pick.push else 100
            async with asyncio.timeout(limit):
                await self.pick.execute()
        except asyncio.CancelledError:
            if not self.stopping:
                self.say("Run cancelled.")
        except Exception as error:
            while isinstance(error, BaseExceptionGroup):
                error = error.exceptions[0]
            detail = str(error) if isinstance(error, (ValueError, MotionFailed)) else type(error).__name__
            if self.mode == "power":
                detail += f" Check Arm {data['arm']} torque status and keep it supported."
            if self.mode == "moving" and self.pick.robot is not None:
                if isinstance(self.pick, Sequence):
                    self.locked |= 1 in self.pick.groups
                    self.local_locked |= 2 in self.pick.groups
                    detail += " Inspect the involved arms before restarting main."
                else:
                    self.locked = True
                    detail += " Inspect Arm 1 before restarting main."
                detail += " If still moving, use the power switch."
            self.say("Run ended · " + detail)
        finally:
            if self.mode != "review":
                self.clear()
            self.stopping = False

    async def stop_real(self, robot):
        async def cloud_stop():
            if robot is None or (robot.session_stop is not None and robot.session_stop.done()):
                await stop_arm(ROBOT)
            else:
                await robot.end_session()

        async def request(number, command):
            try:
                await command
            except Exception:
                if number == 1:
                    self.locked = True
                else:
                    self.local_locked = True
                self.say(f"Arm {number} Stop unconfirmed. If moving, use the power switch.")
                return "unconfirmed"
            self.say(f"Arm {number} controller acknowledged Stop.")
            return "acknowledged"

        try:
            cloud, local = await asyncio.gather(
                request(1, cloud_stop()),
                request(2, stop_local_arm(server.SETTINGS["local_arm2"])),
            )
            self.say(f"Stop · Arm 1 {cloud} · Arm 2 {local}. Check both arms. If moving, use the power switch.")
        finally:
            self.stop_task = None

    async def stop(self, *, physical=False):
        self.start_key = secrets.token_urlsafe()
        real_run = self.mode in ("planning", "review", "moving", "power")
        if (physical or real_run) and self.stop_task is None:
            robot = self.pick.robot if self.pick else None
            if robot:
                robot.request_interrupt("Operator stop", now=True)
            self.say("Stop requested for both arms. If motion continues, use the power switch.")
            # The first stop handle is exclusively for Cloud Arm 1.
            cloud_robot = self.pick.robots.get(1) if isinstance(self.pick, Sequence) else robot
            self.stop_task = asyncio.create_task(self.stop_real(cloud_robot))
        if self.mode == "idle" or self.stopping or (physical and self.mode == "sim"):
            return
        if self.mode == "review":
            self.say("Plan discarded.")
            self.clear()
            return
        self.stopping = True
        if self.mode == "sim":
            self.say("Simulation stop requested.")
            while not self.process and self.mode == "sim":
                await asyncio.sleep(.02)
            if self.process and self.process.returncode is None:
                try:
                    os.killpg(self.process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        else:
            # Do not cancel the session while it is already sending Stop.
            if self.pick and self.pick.robot and self.pick.robot.session_stop is not None:
                return
            task = self.task
            task.cancel()
            await asyncio.sleep(0)
            if task.cancelled() and self.task is task:
                self.clear()
                self.stopping = False

    async def watch(self):
        while True:
            await asyncio.sleep(.1)
            now = time.monotonic()
            if self.mode == "review" and now > self.expires:
                self.say("Plan expired. Take fresh images.")
                self.clear()
            if self.mode in ("planning", "review", "moving") and not self.stopping and now - self.beat > 1.8:
                await self.stop()

    async def handle(self, action, data):
        tab = data.get("tab")
        if not isinstance(tab, str) or len(tab) != 36:
            raise ValueError("Refresh the dashboard.")
        now = time.monotonic()
        if action in ("sequence-load", "sequence-save", "sequence-reset"):
            if action != "sequence-load" and self.mode != "idle":
                raise ValueError("Stop the current run before editing a saved sequence.")
            return await asyncio.to_thread(saved_sequence, action, data)
        if action == "preview":
            poses = data.get("poses")
            if not isinstance(poses, dict) or len(poses) > 2:
                raise ValueError("Choose up to two recorded arm poses.")
            return dict(points={n: await asyncio.to_thread(pose_points, q) for n, q in poses.items()})
        if action == "limits":
            number = data.get("arm")
            if type(number) is not int or number not in (1, 2):
                raise ValueError("Choose Arm 1 or 2.")
            try:
                async with asyncio.timeout(8):
                    return dict(limits=await recorder_limits(server.SETTINGS, number))
            except Exception as error:
                raise ValueError(f"Arm {number} limits unavailable.") from error
        if action == "stop":
            await self.stop(physical=data.get("physical") is True)
        elif action == "power":
            n = data.get("arm")
            if (type(n) is not int or n not in (1, 2) or (self.locked if n == 1 else self.local_locked)
                    or self.mode != "idle" or self.stopping or self.stop_task
                    or data.get("startKey") != self.start_key or type(data.get("release")) is not bool
                    or data.get("supported") is not True or not data.get("calibration")):
                raise ValueError("Check the arm and confirm the torque change again.")
            self.mode, self.owner, self.beat = "power", tab, now
            self.start_key = secrets.token_urlsafe()
            self.task = asyncio.create_task(self.run(data))
        elif action == "cancel":
            if self.mode != "review" or self.owner != tab or self.confirm != data.get("confirm"):
                raise ValueError("No pending review.")
            self.clear()
            self.say("Review cancelled. No motion sent.")
        elif action in ("roll", "return-home"):
            expected = Home if action == "return-home" else WristCheck
            if (self.mode != "review" or self.owner != tab or self.confirm != data.get("confirm")
                    or not isinstance(self.pick, expected) or self.stop_task or self.locked
                    or now > self.expires or now-self.beat > 1.5 or self.stopping):
                raise ValueError("No current confirmed plan. Start again.")
            self.mode, self.confirm = "moving", None
            self.task = asyncio.create_task(self.run(data))
        elif action in ("sim", "pick-and-place", "push", "wrist", "home", "set-home", "sequence"):
            if self.locked and action not in ("sim", "sequence"):
                raise ValueError("Inspect the arm and restart main before planning again.")
            if self.mode != "idle" or self.stopping or self.stop_task:
                raise ValueError("Stop the current run first.")
            if data.get("startKey") != self.start_key:
                raise ValueError("Expired start request. Refresh the dashboard.")
            if action == "set-home":
                try:
                    observation(need_model=False)
                    self.home = Home.pose(server.latest["angles"])
                except MotionFailed as error:
                    raise ValueError(str(error)) from error
                self.start_key = secrets.token_urlsafe()
                self.say("Home saved for this dashboard session. Arm 1 stayed in place.")
            elif action == "sim":
                simulation_settings(data["settings"])
            else:
                self.last_views = None
                if action == "sequence":
                    sequence = Sequence(self.say, data)
                    if (1 in sequence.groups and self.locked) or (2 in sequence.groups and self.local_locked):
                        raise ValueError("Inspect the locked arm and restart main before playback.")
                    self.pick = sequence
                elif action == "home":
                    self.pick = Home(self.say, self.home)
                elif action == "wrist":
                    self.pick = WristCheck(self.say)
                else:
                    self.pick = Pick(self.say, push=action == "push")
                action = "planning"
            if action != "set-home":
                self.events = []
                self.mode, self.owner, self.beat = action, tab, now
                self.task = asyncio.create_task(self.run(data))
        elif action == "state":
            if self.owner == tab and data.get("watching") is True:
                self.beat = now
        elif action != "settings":
            raise ValueError("Unknown request.")
        captured = self.pick.last_views if isinstance(self.pick, Pick) else self.last_views
        images = None
        if action == "state" and data.get("watching") and captured and data.get("seen") != captured[0]:
            images = dict(at=captured[0], inputs=captured[1])
        return dict(mode=self.mode, stopping=self.stopping or self.stop_task is not None, events=self.events,
                    closeDegrees=server.SETTINGS["local_arm2"]["close_degrees"],
                    openDegrees=server.SETTINGS["local_arm2"]["open_degrees"],
                    agentViews=images,
                    samples={1: server.latest, 2: server.arm2_sample} if data.get("recorder") else None,
                    stopsBoth=True, localLocked=self.local_locked,
                    wristCheck=isinstance(self.pick, WristCheck), homeReview=isinstance(self.pick, Home),
                    homeSaved=self.home is not None, locked=self.locked,
                    startKey=self.start_key if self.mode == "idle" and not self.stop_task and
                    (data.get("watching") is True or data.get("simulation") is True) else None,
                    confirm=self.confirm if self.owner == tab else None,
                    nearMM=round((L.WALL_NEAR - L.PAN_X)*1000, 1),
                    defaults=DEFAULTS if action == "settings" else None, motors=MOTORS, wrist=WRIST,
                    location=server.SETTINGS["physical"]["location_name"], robotId=ROBOT)


class Dashboard(server.Viewer):
    def page(self):
        return super().page().replace(b"</html>", b'<script type="module" src="/controls.js"></script></html>')

    def do_GET(self):
        if self.path == "/controls.js" and self.headers.get("Host") == HOST:
            return self.respond("text/javascript", (BASE / "controls.js").read_bytes())
        super().do_GET()

    def do_POST(self):
        if not self.path.startswith("/control/"):
            return super().do_POST()
        if (self.headers.get("Host") != HOST or self.headers.get("Origin") != "http://" + HOST
                or self.headers.get("X-Table19") != "control" or self.headers.get("Transfer-Encoding")
                or self.headers.get("Content-Type") != "application/json"):
            return self.send_error(403)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length < 16384:
                raise ValueError("Invalid request length.")
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                raise ValueError("Invalid request.")
            action = self.path.removeprefix("/control/")
            future = asyncio.run_coroutine_threadsafe(self.server.control.handle(action, data), self.server.loop)
            result = future.result(timeout=9 if action == "limits" else 3)
            self.respond("application/json", json.dumps(result).encode())
        except (ValueError, KeyError, TimeoutError, MotionFailed) as error:
            self.respond("application/json", json.dumps(dict(error=str(error))).encode(), 409)

    def log_request(self, code, size="-"):
        if not self.path.startswith("/control/"):
            super().log_request(code, size)


async def main():
    server.SETTINGS["live_cameras"]["robot_id"] = ROBOT
    with ThreadingHTTPServer(("127.0.0.1", 8191), Dashboard) as http:
        http.loop = asyncio.get_running_loop()
        control = http.control = Control()
        threading.Thread(target=http.serve_forever, daemon=True).start()
        print("Table 19 controls · http://" + HOST, flush=True)
        threading.Thread(target=webbrowser.open, args=("http://" + HOST,), daemon=True).start()
        try:
            await control.watch()
        finally:
            await control.stop()
            if control.task:
                await asyncio.gather(control.task, return_exceptions=True)
            if control.stop_task:
                await control.stop_task
            http.shutdown()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
    except OSError as error:
        if error.errno != server.errno.EADDRINUSE:
            raise
        sys.exit("Port 8191 is busy. Close the old viewer or demo, then run pixi run main.")
