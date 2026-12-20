"""Standalone, supervised gripper controls. Only the asyncio loop touches the robot."""
import asyncio
import json
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from so101.robot import GRIPPER_SPAN, MotionFailed

PAGE = Path(__file__).resolve().parents[2] / "website/gripper.html"
HOST = "127.0.0.1:8192"
LOCK, UNLOCK = "/fault/gripper/lock", "/fault/gripper/unlock"
TARGETS = {"/open": .8, "/close": .1}   # jaw radians, clear of the end stops
TOLERANCE = .03                         # fraction of calibrated travel


class Panel:
    def __init__(self, robot, mode, robot_id):
        self.robot = robot
        self.info = dict(mode=mode, robot=robot_id, session=secrets.token_urlsafe())
        self.status, self.detail = "busy", "Checking arm feedback."
        self.opening = None
        self.job = None

    async def request(self, path):
        code = 200
        if path == "/stop":
            await self.stop("Stopped by operator.")
            if self.status != "stopped":
                code = 503
        elif path == "/status":
            pass
        elif self.status not in ("free", "locked"):
            code = 409
        elif path == UNLOCK:
            self.robot.locked_opening = None
            self.status, self.detail = "free", "Unlocked. Waiting for a new command."
        elif path == LOCK and self.status == "locked":
            pass
        elif path == LOCK and self.opening < .5:
            code, self.detail = 409, "Open the empty jaws before locking."
        else:
            self.status = "pending" if path == LOCK else "busy"
            self.detail = "Checking that the arm and jaws are still."
            self.job = asyncio.create_task(self.execute(path))
            code = 202
        return code, dict(self.info, status=self.status, opening=self.opening,
                          locked_opening=self.robot.locked_opening, detail=self.detail)

    async def stop(self, reason):
        if self.robot.halt.is_set() and self.status != "unconfirmed":
            return
        self.status, self.detail = "busy", "Waiting for stop confirmation."
        self.opening = None
        self.robot.request_interrupt(reason, now=True)
        try:
            async with asyncio.timeout(2):
                if (await self.robot.stop()).completed:
                    self.status, self.detail = "stopped", reason
                    return
        except Exception:
            pass
        self.status, self.detail = "unconfirmed", "Stop unconfirmed. Use the power switch."

    async def watch(self):
        """Keep checking even when no browser is polling."""
        try:
            while not self.robot.halt.is_set():
                job = self.job
                busy = job is not None and not job.done()
                try:
                    _, jaw, _, _ = await self.robot.gripper_feedback(running=busy)
                except MotionFailed:
                    if job is not self.job:
                        continue
                    raise
                if self.robot.halt.is_set():
                    return
                if job is not self.job or busy and job.done():
                    continue
                self.opening = jaw
                if self.status == "busy" and self.job is None:
                    self.status, self.detail = "free", "Ready."
                lock = self.robot.locked_opening
                if lock is not None and abs(jaw - lock) > TOLERANCE:
                    raise MotionFailed("Jaws drifted from the lock.")
                await asyncio.sleep(.1)
        except Exception as error:
            self.opening = None
            await self.stop(str(error) if isinstance(error, MotionFailed) else "Feedback unavailable.")

    async def execute(self, path):
        try:
            async with asyncio.timeout(8):
                stamp, jaw, pose, _ = await self.robot.gripper_feedback()
                await asyncio.sleep(.15)
                now, opening, joints, revision = await self.robot.gripper_feedback()
                if now <= stamp or abs(jaw - opening) > .01 or abs(pose - joints).max() > .02:
                    raise MotionFailed("No fresh stationary reading.")
                if path == LOCK and opening < .5:
                    raise MotionFailed("The jaws are no longer open.")
                lock = self.robot.locked_opening
                if lock is not None and abs(opening - lock) > TOLERANCE:
                    raise MotionFailed("Jaws drifted from the lock.")
                target = opening * GRIPPER_SPAN if path == LOCK else TARGETS[path]
                if self.robot.halt.is_set():
                    return
                self.detail = "Verifying the hold." if path == LOCK else "Checking the jaw position."
                await self.robot.gripper(target, speed=.4, revision=revision)
                end, _, _, _ = await self.robot.gripper_feedback()
                await asyncio.sleep(.15)
                after, actual, final, _ = await self.robot.gripper_feedback()
                expected = lock if lock is not None else target / GRIPPER_SPAN
                if after <= max(now, end) or abs(actual - expected) > TOLERANCE or abs(final - pose).max() > .02:
                    raise MotionFailed("Could not verify the jaw position and stationary arm.")
                if self.robot.halt.is_set():
                    return
                if path == LOCK:
                    self.robot.locked_opening = opening
                self.opening = actual
                if self.robot.locked_opening is not None:
                    self.status, self.detail = "locked", "Verified the jaws held their position."
                else:
                    self.status, self.detail = "free", "Verified the jaw position."
        except Exception:
            await self.stop("Could not confirm safe motion. Check the arm and feedback.")


def serve_page(loop, robot, mode, robot_id):
    panel = Panel(robot, mode, robot_id)

    class Page(BaseHTTPRequestHandler):
        def reply(self, code, body, kind="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Security-Policy", "frame-ancestors 'none'")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def dispatch(self):
            result = asyncio.run_coroutine_threadsafe(panel.request(self.path), loop)
            try:
                code, info = result.result(3)
            except TimeoutError:
                result.cancel()
                return self.reply(503, b"{}")
            self.reply(code, json.dumps(info, allow_nan=False).encode())

        def do_GET(self):
            if self.headers.get("Host") != HOST:
                return self.reply(403, b"{}")
            if self.path == "/":
                return self.reply(200, PAGE.read_bytes(), "text/html; charset=utf-8")
            if self.path == "/status":
                return self.dispatch()
            self.reply(404, b"{}")

        def do_POST(self):
            if (self.headers.get("Host") != HOST or self.headers.get("Origin") != f"http://{HOST}"
                    or self.headers.get("X-Control") != "gripper"
                    or self.path != "/stop" and self.headers.get("X-Session") != panel.info["session"]):
                return self.reply(403, b"{}")
            if self.headers.get("Content-Length", "0") != "0" or "Transfer-Encoding" in self.headers:
                return self.reply(400, b"{}")
            if self.path not in (LOCK, UNLOCK, "/stop", *TARGETS):
                return self.reply(404, b"{}")
            self.dispatch()

        def log_message(self, *_):
            pass

    class Server(ThreadingHTTPServer):
        async def close(self):
            await panel.stop("Panel closed.")
            watcher.cancel()
            await asyncio.gather(watcher, *([panel.job] if panel.job else []), return_exceptions=True)
            await asyncio.to_thread(self.shutdown)
            self.server_close()

    server = Server(("127.0.0.1", 8192), Page)
    watcher = loop.create_task(panel.watch())
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"{mode} gripper panel at http://{HOST}", flush=True)
    return server
