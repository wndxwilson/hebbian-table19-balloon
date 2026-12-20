"""Local read-only SO-101 viewer. Start with pixi run viewer."""
import asyncio
import json
import threading
import time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from so101.robot import cloud_reader, observe_arm, wrist_frames, GRIPPER_SPAN
from website.assets import CACHE, prepare

PUBLIC = Path(__file__).with_name("public")
latest = None
camera = None
camera_until = 0


def frame(arm):
    if len(arm.measured_joints) != 5 or arm.gripper_opening is None:
        return None
    return dict(arm=arm.arm, mode=arm.mode.value, angles=arm.measured_joints,
                opening=arm.gripper_opening, span=GRIPPER_SPAN,
                sampled=int(arm.sampled_unix_nano.root) // 1_000_000,
                tip=arm.tool.model_points[-1].root if arm.tool and arm.tool.model_points else None)


async def watch_camera(client):
    global camera
    frames = None
    while True:
        if time.monotonic() >= camera_until:
            camera = None
            await asyncio.sleep(.2)
            continue
        try:
            async with asyncio.timeout(5):
                if frames is None:
                    frames = wrist_frames(client)
                jpeg = await anext(frames)
            camera = time.monotonic(), jpeg
            await asyncio.sleep(.15)
        except Exception as error:
            frames = camera = None
            print(f"Wrist camera unavailable ({type(error).__name__})", flush=True)
            await asyncio.sleep(2)


async def watch():
    global latest, camera
    while True:
        try:
            async with cloud_reader() as client, asyncio.TaskGroup() as tasks:
                tasks.create_task(watch_camera(client))
                async for arm in observe_arm(client):
                    latest = frame(arm)
        except Exception as error:
            latest = camera = None
            print(f"Cloud unavailable ({type(error).__name__}). Retrying in 5s.", flush=True)
            await asyncio.sleep(5)


class Viewer(SimpleHTTPRequestHandler):
    def do_HEAD(self):
        self.send_error(405)

    def respond(self, kind, body, status=200):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        global camera_until
        if self.headers.get("Host") not in ("127.0.0.1:8191", "localhost:8191"):
            return self.send_error(403)
        if self.path == "/camera.jpg":
            if self.headers.get("Sec-Fetch-Site") not in (None, "same-origin"):
                return self.send_error(403)
            now = time.monotonic()
            camera_until = now + 1
            current = camera
            if current and now - current[0] < 2:
                return self.respond("image/jpeg", current[1])
            return self.respond("image/jpeg", b"", 204)
        if self.path == "/state":
            data = latest
            if data and abs(time.time() * 1000 - data["sampled"]) > 3000:
                data = None
            return self.respond("application/json", json.dumps(data, allow_nan=False).encode())
        self.directory = str(PUBLIC)
        if self.path.startswith("/assets/"):
            self.directory = str(CACHE)
            self.path = self.path.removeprefix("/assets")
        super().do_GET()

    def log_request(self, code, size="-"):
        if self.path not in ("/state", "/camera.jpg"):
            super().log_request(code, size)


if __name__ == "__main__":
    prepare()
    with ThreadingHTTPServer(("127.0.0.1", 8191), Viewer) as server:
        threading.Thread(target=asyncio.run, args=(watch(),), daemon=True).start()
        print("Viewer at http://127.0.0.1:8191", flush=True)
        server.serve_forever()
