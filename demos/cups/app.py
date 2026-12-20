"""The live demo: RUA, the harness, and a control page at http://127.0.0.1:8800

    pixi run sim                 two simulated arms (--arms 1 for one)
    pixi run real                one real arm whose RUA server is already running (--arms 2 for two)
"""
import argparse
import asyncio
import contextlib
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

from sim.link import SimLink
from sim.start import Sim, add_viewer_argument
from so101.model import arm_model
from so101.robot import ARMS, Rua

from . import layout as L
from .harness import Harness

PAGE = (Path(__file__).parent / "page.html").read_bytes()


def serve_page(port, loop, rua, harness, status, link, view):
    def call(coroutine, seconds=5):
        return asyncio.run_coroutine_threadsafe(coroutine, loop).result(seconds)

    class Page(BaseHTTPRequestHandler):
        def reply(self, body, kind="application/json", code=200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self.reply(PAGE, "text/html; charset=utf-8")
            elif path == "/status":
                s = json.loads(status.read_text()) if status.exists() else {}
                self.reply(json.dumps({**s, "goals": list(L.GOALS), "sim": link is not None}).encode())
            elif path == "/view.jpg":
                try:
                    jpeg = cv2.imencode(".jpg", call(rua.image(view)))[1].tobytes()
                    self.reply(jpeg, "image/jpeg")
                except Exception as error:
                    self.reply(str(error).encode(), "text/plain", 503)
            else:
                self.reply(b"", code=404)

        def do_POST(self):
            # a custom header keeps other web pages from driving the arm through the browser
            if self.headers.get("X-Cups") != "1":
                return self.reply(b"", code=403)
            action = self.path.strip("/")
            if action == "stop":
                loop.call_soon_threadsafe(harness.stop)
            elif action == "resume":
                loop.call_soon_threadsafe(harness.resume)
            elif action == "knock" and link:
                loop.call_soon_threadsafe(knock, harness, link)
            elif action.startswith("goal/") and action[5:] in L.GOALS:
                loop.call_soon_threadsafe(harness.set_goal, action[5:])
            else:
                return self.reply(b"", code=404)
            self.reply(b"{}")

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Page)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"control page: http://127.0.0.1:{port}", flush=True)
    return server


def knock(harness, link):
    """The judge's finger, simulator only: flick a cup with nothing on top."""
    up = harness.scene.filled
    top = [s for s in up if not any(s in L.SUPPORTS[u] for u in L.SUPPORTS if u in up)]
    if top:
        x, y, z = L.SLOTS[str(np.random.choice(sorted(top)))]
        link("flick", target=[x, y, z + .055], direction=[float(np.random.uniform(-.6, .6)), 1.0])


async def run(args, sim):
    link = None
    if sim:
        link = SimLink(sim.work)
    status = (sim.work if sim else Path("out")) / "status.json"
    status.parent.mkdir(exist_ok=True)
    arms = sim.arms if sim else ARMS[args.arms]
    async with Rua(arms, "sim_" if sim else "") as rua:
        harness = Harness(rua, arm_model, status, speed=2.2 if sim else 0.8)
        harness.stopped = True
        harness.log("ready: choose a pyramid to start")
        serve_page(args.page_port, asyncio.get_running_loop(), rua, harness, status, link,
                   ("hero" if len(arms) == 1 else "pair") if sim else "overhead")
        while True:
            finished = await harness.build()
            if not finished:
                harness.stopped = True
                harness.publish()
            # finished: keep looking, and rebuild if someone knocks a cup or asks for a new goal
            while not harness.stopped and harness.goal <= harness.scene.filled and not harness.surplus():
                await asyncio.sleep(.4)
                _, gone = await harness.look()
                harness.knocked(gone)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", action="store_true")
    ap.add_argument("--arms", type=int, choices=(1, 2), help="default: 2 in the simulator, 1 for real")
    ap.add_argument("--port", type=int, default=8792)
    ap.add_argument("--page-port", type=int, default=8800)
    ap.add_argument("--record", type=Path)
    add_viewer_argument(ap)
    args = ap.parse_args()
    args.arms = args.arms or (1 if args.real else 2)
    if args.real:
        start = contextlib.nullcontext()
    else:
        start = Sim("demos.cups", port=args.port, record=args.record, arms=args.arms, viewer=args.viewer)
    with contextlib.suppress(KeyboardInterrupt), start as sim:
        asyncio.run(run(args, sim))


if __name__ == "__main__":
    main()
