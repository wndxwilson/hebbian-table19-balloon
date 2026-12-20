"""A local, read-only view of one running simulator, keyed by its RUA port."""
import asyncio
import base64
import json
import time
from contextlib import suppress
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1] / "out" / "cameras"


def read_monitor(port):
    ROOT.mkdir(parents=True, exist_ok=True)
    (ROOT / f"{port}.watch").touch()
    try:
        return (ROOT / f"{port}.json").read_bytes()
    except FileNotFoundError:
        return b"null"


def thumbnail(image):
    if image.shape[1] > 800:
        scale = 800 / image.shape[1]
        image = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])[1]
    return "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")


class Monitor:
    def __init__(self, rua, port, active_arm, model):
        self.rua = rua
        self.path = ROOT / f"{port}.json"
        self.refresh = asyncio.Event()
        self.names = {f"arm{i}": f"{arm}_wrist" for i, arm in enumerate(rua.names, 1)}
        self.names["overhead"] = "overhead"
        self.state = dict(arm=active_arm, model=model, cameras=dict.fromkeys(self.names),
                          inputs=None, observation=0, log=[], finished=False)

    def save(self):
        # A separately launched viewer can read this without connecting to the robot.
        self.state["updated"] = time.time()
        tmp = self.path.with_suffix(".tmp")
        try:
            tmp.write_text(json.dumps(self.state))
            tmp.replace(self.path)
        except OSError as error:
            if not getattr(self, "warned", False):
                print(f"Camera dashboard unavailable ({type(error).__name__})", flush=True)
                self.warned = True

    def observation(self, views):
        self.state["inputs"] = views
        self.state["observation"] += 1
        self.save()

    async def stream(self):
        # Limit extra renders to one at a time, shared by every browser tab.
        watch = self.path.with_suffix(".watch")
        while True:
            try:
                watching = time.time() - watch.stat().st_mtime <= 2
            except OSError:
                watching = False
            if not watching and not self.refresh.is_set():
                with suppress(TimeoutError):
                    await asyncio.wait_for(self.refresh.wait(), .3)
                continue
            self.refresh.clear()
            for slot, name in self.names.items():
                try:
                    async with asyncio.timeout(1.5):
                        frame = await self.rua.image(name)
                    image = await asyncio.to_thread(thumbnail, frame)
                    self.state["cameras"][slot] = dict(image=image, at=time.time())
                except Exception:
                    self.state["cameras"][slot] = None
                await asyncio.sleep(.08)
            self.save()

    async def __aenter__(self):
        ROOT.mkdir(parents=True, exist_ok=True)
        self.save()
        self.task = asyncio.create_task(self.stream())
        return self

    async def __aexit__(self, *exc):
        self.task.cancel()
        with suppress(asyncio.CancelledError):
            await self.task
        self.state["finished"] = True
        self.save()
