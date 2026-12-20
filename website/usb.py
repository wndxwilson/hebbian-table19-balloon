"""Read the named Mac USB camera only while the local Live page is polling."""
import asyncio
import base64
import sys
import threading
import time
from collections import deque

import cv2
import numpy as np


class UsbCamera:
    def __init__(self, name, size, crop=None):
        self.name = name
        self.size = size
        self.crop = crop if crop is not None else [0, 0, *size]
        self.frames = deque(maxlen=12)
        self.lock = threading.Lock()
        self.worker = None
        self.until = 0
        self.status = "Waiting for USB camera"

    def poll(self):
        with self.lock:
            self.until = time.monotonic() + 2
            if not self.worker or not self.worker.is_alive():
                self.worker = threading.Thread(target=asyncio.run, args=(self.stream(),), daemon=True)
                self.worker.start()
            return self.frames[-1] if self.frames else None

    def closest(self, stamp):
        with self.lock:
            return min(self.frames, key=lambda frame: abs(frame["at"] - stamp), default=None)

    async def stream(self):
        if sys.platform != "darwin":
            self.status = "USB capture requires macOS AVFoundation"
            return
        if not isinstance(self.crop, list) or len(self.crop) != 4:
            self.status = "Expected four pixel values in usb_crop"
            return
        x, y, width, height = self.crop
        if (not self.name or ":" in self.name or self.name.isdigit() or self.name.lower() == "default"
                or any(type(n) is not int or n < 0 or n % 2 for n in self.crop)
                or not width or not height or x + width > self.size[0] or y + height > self.size[1]):
            self.status = "Check usb_device and usb_crop in config.toml"
            return
        while time.monotonic() < self.until:
            proc = None
            try:
                self.status = "Opening " + self.name
                proc = await asyncio.create_subprocess_exec(
                    "ffmpeg", "-nostdin", "-loglevel", "error", "-f", "avfoundation",
                    "-framerate", "30", "-video_size", f"{self.size[0]}x{self.size[1]}", "-pixel_format", "uyvy422",
                    "-i", self.name + ":none", "-an", "-vf", f"fps=6,crop={width}:{height}:{x}:{y}",
                    "-pix_fmt", "bgr24", "-f", "rawvideo", "pipe:1", stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.DEVNULL)
                while time.monotonic() < self.until:
                    raw = await asyncio.wait_for(proc.stdout.readexactly(width * height * 3), 5)
                    at = time.time()
                    image = np.frombuffer(raw, np.uint8).reshape(height, width, 3)
                    jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 92])[1]
                    url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
                    with self.lock:
                        self.frames.append(dict(name=self.name, image=url, at=at))
                    self.status = "USB connected"
            except (OSError, asyncio.IncompleteReadError, TimeoutError, cv2.error):
                self.status = f"Check {self.name} connection and macOS camera permission"
            finally:
                if proc and proc.returncode is None:
                    try:
                        proc.kill()
                    except ProcessLookupError:
                        pass
                    await proc.communicate()
                with self.lock:
                    self.frames.clear()
            if time.monotonic() < self.until:
                await asyncio.sleep(2)
