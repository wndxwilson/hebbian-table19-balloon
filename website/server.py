"""Local read-only SO-101 viewer. Start with pixi run viewer."""
import asyncio
import base64
import errno
import json
import os
import re
import subprocess
import threading
import time
import tomllib
from contextlib import suppress
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from so101.robot import arm_issue, camera_frame, camera_names, cloud_reader, local_feedback, observe_arm, GRIPPER_SPAN
from demos.wall.layout import VIEWER_PREVIEW
from website.assets import CACHE, prepare
from website.monitor import read_monitor
from website.usb import UsbCamera

PUBLIC = Path(__file__).with_name("public")
with (PUBLIC.parents[1] / "config.toml").open("rb") as file:
    SETTINGS = tomllib.load(file)
video = SETTINGS["live_cameras"]
overhead = UsbCamera(video["usb_device"], (1280, 720), video["usb_crop"])
wrist2 = UsbCamera(video["arm2"], (640, 480))
arm2_status = "Checking local Arm 2"
arm2_sample = None
ROBOT = video.get("robot_id") or os.getenv("RUA_ROBOT") or SETTINGS["physical"]["robot_id"]
analysis_lock = threading.Lock()
model_lock = threading.Lock()
model_status = (False, "Checking model", 0)
cloud_status = "Connecting"
latest = None
cameras = {}
available = []
camera_until = 0
startup_lock = threading.Lock()
asset_lock = threading.Lock()
watching = False
watching_local = False
assets_ready = False


def start_cloud_reader():
    start_local_reader()
    global watching
    with startup_lock:
        if not watching:
            threading.Thread(target=asyncio.run, args=(watch(),), daemon=True).start()
            watching = True


def start_local_reader():
    global watching_local
    with startup_lock:
        if not watching_local:
            threading.Thread(target=asyncio.run, args=(watch_local(),), daemon=True).start()
            watching_local = True


async def watch_local():
    global arm2_status, arm2_sample
    def update(arm, calibration):
        global arm2_sample
        sample = frame(arm)
        sample.update(span=calibration["span"], calibration=calibration["id"])
        arm2_sample = sample

    async for status in local_feedback(SETTINGS["local_arm2"], update):
        arm2_status = status
        if status not in ("Holding", "Disabled", "Moving"):
            arm2_sample = None


def ensure_assets():
    global assets_ready
    # The first model download can take seconds. Keep live feedback responsive.
    with asset_lock:
        if not assets_ready:
            prepare()
            assets_ready = True


def frame(arm):
    if arm.sampled_unix_nano is None or len(arm.measured_joints) != 5 or arm.gripper_opening is None:
        return dict(sampled=None, mode=arm.mode.value, issue=arm_issue(arm))
    return dict(arm=arm.arm, mode=arm.mode.value, angles=arm.measured_joints, rest=arm.rest_pose,
                issue=arm_issue(arm),
                command_active=arm.active_command is not None,
                fault=bool(arm.fault or arm.active_trip or arm.recovery_issue), interlocked=bool(arm.interlocks),
                opening=arm.gripper_opening, span=GRIPPER_SPAN,
                sampled=int(arm.sampled_unix_nano.root) // 1_000_000,
                tip=arm.tool.model_points[-1].root if arm.tool and arm.tool.model_points else None)


def refresh_model():
    global model_status
    try:
        from agent.live import check_model
        ok, detail = asyncio.run(check_model(SETTINGS["agent"]))
        model_status = (ok, detail, time.monotonic() + (120 if ok else 15))
    except (ImportError, KeyError):
        model_status = (False, "Check Pixi install and agent settings", time.monotonic() + 15)
    finally:
        model_lock.release()


def model_check():
    model_ok, model_detail, expires = model_status
    if time.monotonic() >= expires:
        model_ok, model_detail = False, "Checking model"
        if model_lock.acquire(blocking=False):
            threading.Thread(target=refresh_model, daemon=True).start()
    return model_ok, model_detail


def arm2_view():
    local = wrist2.poll()
    if local and abs(time.time()-local["at"]) < 1:
        return local


def readiness(pair):
    """The browser and the Start handler share the same live vision checks."""
    arm = latest
    now = time.time()
    fresh = arm is not None and arm["sampled"] is not None and -.25 <= now - arm["sampled"] / 1000 <= 1
    issue = arm.get("issue") if arm else None
    if fresh:
        arm_detail = arm["mode"].capitalize()
        if issue:
            arm_detail += " · motion blocked"
        if arm_detail == "Holding" and arm["command_active"]:
            arm_detail = "Command active"
    else:
        arm_detail = "Stale feedback" if arm else "Waiting for feedback"
    wrist = cameras.get("arm1")
    wrist_ok = bool(wrist and abs(now - wrist["at"]) <= 1.5)
    usb = overhead.closest(now)
    usb_ok = bool(usb and abs(now - usb["at"]) <= 1.5)
    model_ok, model_detail = model_check()
    checks = {
        "cloud": (cloud_status == "Connected", cloud_status),
        "arm": (fresh and not arm["fault"] and not arm["interlocked"] and not arm["command_active"] and
                arm["mode"] in ("holding", "disabled"), arm_detail),
        "wrist": (wrist_ok, "Receiving" if wrist_ok else "Waiting for RUA video"),
        "usb": (usb_ok, "Receiving" if usb_ok else overhead.status),
        "pair": (pair is not None, f"~{pair[1]} ms apart" if pair else "Waiting for a close pair"),
        "openai": (model_ok, model_detail),
    }
    result = {name: dict(ok=ok, detail=detail) for name, (ok, detail) in checks.items()}
    if issue:
        result["arm"]["issue"] = issue if fresh else "Last RUA report · " + issue
    return result


async def watch_camera(client):
    global cameras, available
    name = SETTINGS["live_cameras"]["arm1"]
    refresh = 0
    while True:
        if time.monotonic() >= camera_until:
            cameras = {}
            await asyncio.sleep(.2)
            continue
        if time.monotonic() >= refresh:
            async with asyncio.timeout(4):
                available = await camera_names(client)
            refresh = time.monotonic() + 5
        if name in available:
            try:
                async with asyncio.timeout(2):
                    jpeg, stamp = await camera_frame(client, name)
                image = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
                cameras = {"arm1": dict(image=image, at=stamp, name=name)}
            except Exception:
                cameras = {}
        else:
            cameras = {}
        await asyncio.sleep(.22)


def live_pair(*, after=None):
    """Use wrist capture time and the nearest locally received USB frame."""
    wrist = cameras.get("arm1")
    if not wrist:
        return None
    usb = overhead.closest(wrist["at"])
    now = time.time()
    if not usb or max(abs(now - f["at"]) for f in (wrist, usb)) > 1.5:
        return None
    if after is not None and min(wrist["at"], usb["at"]) <= after:
        return None
    gap = abs(wrist["at"] - usb["at"])
    if gap > .5:
        return None
    return {"wrist": wrist["image"], "overhead": usb["image"]}, round(gap * 1000)


async def watch():
    global latest, cameras, available, cloud_status
    while True:
        try:
            async with cloud_reader(ROBOT) as client, asyncio.TaskGroup() as tasks:
                tasks.create_task(watch_camera(client))
                async for arm in observe_arm(client):
                    latest = frame(arm)
                    cloud_status = "Connected"
        except Exception as error:
            latest, cameras, available = None, {}, []
            cloud_status = ("Sign in to RUA Cloud" if isinstance(error, subprocess.CalledProcessError)
                            else "Check RUA login or connection")
            print(f"Cloud unavailable ({type(error).__name__}). Retrying in 5s.", flush=True)
            await asyncio.sleep(5)


def live_sample(last_frame):
    """Share the dashboard reader without starting USB capture or a model check."""
    global camera_until
    camera_until = time.monotonic() + 4
    start_cloud_reader()
    now = time.time()
    arm = latest
    if arm and (arm["sampled"] is None or abs(now - arm["sampled"] / 1000) > 2):
        arm = None
    name = SETTINGS["live_cameras"]["arm1"]
    wrist = cameras.get("arm1")
    if wrist and (wrist["name"] != name or abs(now - wrist["at"]) > 2):
        wrist = None
    if wrist and last_frame == str(round(wrist["at"] * 1000)):
        wrist = dict(name=name, at=wrist["at"])
    status = {"Connecting": "connecting", "Connected": "connected",
              "Sign in to RUA Cloud": "auth"}.get(cloud_status, "unavailable")
    return dict(robot=ROBOT or "Default robot", camera=name, status=status, time=now,
                arm=arm, wrist=wrist, missing=bool(available and name not in available))


class Viewer(SimpleHTTPRequestHandler):
    def page(self):
        return (PUBLIC / "cameras.html").read_bytes()

    def do_HEAD(self):
        self.send_error(405)

    def respond(self, kind, body, status=200):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Security-Policy", "frame-ancestors 'none'")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        with suppress(BrokenPipeError, ConnectionResetError):
            self.wfile.write(body)

    def do_POST(self):
        host = self.headers.get("Host")
        if (self.path != "/analyze" or host not in ("127.0.0.1:8191", "localhost:8191")
                or self.headers.get("Origin") != f"http://{host}"
                or self.headers.get("X-Table19") != "live" or self.headers.get("Content-Length", "0") != "0"
                or self.headers.get("Transfer-Encoding")):
            return self.send_error(403)

        def fail(message, status):
            self.respond("application/json", json.dumps(dict(error=message)).encode(), status)

        if not os.getenv("OPENAI_API_KEY", "").strip():
            return fail("Set OPENAI_API_KEY in .env and restart the viewer.", 503)
        if not analysis_lock.acquire(blocking=False):
            return fail("An analysis is already running.", 409)
        try:
            from agent.live import assess, assess_arm2
            if self.headers.get("X-Table19-Task") == "arm2":
                local = arm2_view()
                if not local:
                    return fail("Waiting for Arm 2 wrist video.", 409)
                try:
                    result = asyncio.run(assess_arm2(SETTINGS["agent"], local["image"],
                                                      feedback="Preview only. No commands issued."))
                except Exception as error:
                    return fail(f"Arm 2 analysis failed ({type(error).__name__}).", 502)
                return self.respond("application/json", json.dumps(
                    dict(inputs={"arm2": local["image"]}, result=result)).encode())
            pair = live_pair()
            for check in readiness(pair).values():
                if not check["ok"]:
                    return fail(check["detail"], 409)
            views, gap = pair
            try:
                push = self.headers.get("X-Table19-Task") == "push"
                result = asyncio.run(assess(SETTINGS["agent"], views, state=latest or {},
                                            available=["push_around"] if push else ["approach", "grasp_lift", "carry_place"],
                                            feedback="Inspect the live table."))
            except TimeoutError:
                return fail("OpenAI timed out. Try a fresh pair.", 504)
            except Exception as error:
                return fail(f"OpenAI could not analyze the images ({type(error).__name__}).", 502)
            self.respond("application/json", json.dumps(dict(inputs=views, result=result, gap=gap)).encode())
        finally:
            analysis_lock.release()

    def do_GET(self):
        global camera_until
        if self.headers.get("Host") not in ("127.0.0.1:8191", "localhost:8191"):
            return self.send_error(403)
        if self.path.split("?", 1)[0] in ("/live", "/live/"):
            return self.respond("text/html; charset=utf-8", (PUBLIC / "live.html").read_bytes())
        if self.path == "/live/sample":
            if (self.headers.get("Sec-Fetch-Site") not in (None, "same-origin")
                    or self.headers.get("X-Table19") != "live"):
                return self.send_error(403)
            data = live_sample(self.headers.get("X-Wrist-Frame"))
            return self.respond("application/json", json.dumps(data, allow_nan=False).encode())
        if self.path == "/api/scene":
            return self.respond("application/json", json.dumps({"preview": {"joints": VIEWER_PREVIEW}}).encode())
        if self.path in ("/wall-view.js", "/canvas-view.js", "/wall-view.css"):
            kind = "text/css" if self.path.endswith(".css") else "text/javascript"
            return self.respond(kind, (PUBLIC.parent / self.path[1:]).read_bytes())
        if self.path.split("?", 1)[0] in ("/", "/cameras"):
            return self.respond("text/html; charset=utf-8", self.page())
        if self.path == "/monitor/arm2":
            if self.headers.get("X-Table19") != "live" or self.headers.get("Sec-Fetch-Site") not in (None, "same-origin"):
                return self.send_error(403)
            start_local_reader()
            local = arm2_view()
            ok, detail = model_check()
            checks = dict(wrist=dict(ok=bool(local), detail="Receiving" if local else wrist2.status),
                          openai=dict(ok=ok, detail=detail))
            return self.respond("application/json", json.dumps(dict(
                cameras={"arm2": local} if local else {}, updated=time.time(), arm=2, sample=arm2_sample,
                arm2Camera=wrist2.status, arm2Status=arm2_status, checks=checks,
                ready=bool(local and ok), model=SETTINGS["agent"]["model"])).encode())
        if match := re.fullmatch(r"/monitor/([1-9][0-9]{0,4})", self.path):
            if self.headers.get("Sec-Fetch-Site") not in (None, "same-origin"):
                return self.send_error(403)
            return self.respond("application/json", read_monitor(int(match[1])))
        if self.path in ("/camera.jpg", "/monitor/live"):
            if self.headers.get("Sec-Fetch-Site") not in (None, "same-origin"):
                return self.send_error(403)
            start_cloud_reader()
            now = time.monotonic()
            camera_until = now + 2
            current = {k: v for k, v in cameras.items() if v and time.time() - v["at"] < 3}
            if self.path == "/monitor/live":
                if self.headers.get("X-Table19") != "live":
                    return self.send_error(403)
                usb = overhead.poll()
                if usb and time.time() - usb["at"] < 2:
                    current["overhead"] = usb
                local = wrist2.poll()
                if local and time.time() - local["at"] < 2:
                    current["arm2"] = local
                checks = readiness(live_pair())
                data = dict(cameras=current, available=available, updated=time.time(), arm=1,
                            arm2Camera=wrist2.status, arm2Status=arm2_status,
                            usb=overhead.status, checks=checks, ready=all(c["ok"] for c in checks.values()),
                            model=SETTINGS["agent"]["model"])
                return self.respond("application/json", json.dumps(data).encode())
            if "arm1" in current:
                return self.respond("image/jpeg", base64.b64decode(current["arm1"]["image"].split(",", 1)[1]))
            return self.respond("image/jpeg", b"", 204)
        if self.path == "/state":
            start_cloud_reader()
            data = latest
            if data and (data["sampled"] is None or abs(time.time() * 1000 - data["sampled"]) > 3000):
                data = None
            return self.respond("application/json", json.dumps(data, allow_nan=False).encode())
        self.directory = str(PUBLIC)
        if self.path.startswith("/assets/"):
            ensure_assets()
            self.directory = str(CACHE)
            self.path = self.path.removeprefix("/assets")
        super().do_GET()

    def log_request(self, code, size="-"):
        if self.path not in ("/state", "/camera.jpg", "/analyze", "/live/sample") and not self.path.startswith("/monitor/"):
            super().log_request(code, size)


def start_dashboard(port):
    """Reuse a running pixi viewer or serve the same site for this demo's lifetime."""
    try:
        server = ThreadingHTTPServer(("127.0.0.1", 8191), Viewer)
    except OSError as error:
        if error.errno != errno.EADDRINUSE:
            print(f"Dashboard unavailable ({error})", flush=True)
            return
        print("Port 8191 in use. Reusing the existing viewer if available.", flush=True)
    else:
        threading.Thread(target=server.serve_forever, daemon=True).start()
    suffix = "" if port == 8792 else f"?port={port}"
    print(f"All cameras: http://127.0.0.1:8191/cameras{suffix}", flush=True)


if __name__ == "__main__":
    with ThreadingHTTPServer(("127.0.0.1", 8191), Viewer) as server:
        print("Live robot and wrist camera: http://127.0.0.1:8191/live", flush=True)
        print("Live vision: http://127.0.0.1:8191/cameras?mode=live", flush=True)
        print("Simulation: http://127.0.0.1:8191/cameras", flush=True)
        server.serve_forever()
