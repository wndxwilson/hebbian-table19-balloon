"""Starts RUA's server with simulated arms and one demo's table, and stops both together."""
import argparse
import ctypes
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

from so101.robot import ARMS

ROOT = Path(__file__).resolve().parent.parent
SERVER = ROOT / "third_party/rua/target/release/hebbian-rua-server"
PROFILES = {1: "arm.toml", 2: "pair.toml"}     # in sim/: RUA simulator defaults plus the soft gripper and wrist camera


def add_viewer_argument(parser):
    desktop = sys.platform == "darwin" or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    parser.add_argument("--viewer", "--mujoco", action=argparse.BooleanOptionalAction, default=desktop,
                        help="show the MuJoCo window (on by default on desktops). Use --no-viewer to run offscreen")


def die_with_parent():
    """Linux only: end this child even if the program that started it is killed outright."""
    if sys.platform == "linux":
        ctypes.CDLL(None).prctl(1, signal.SIGINT)


class Sim:
    def __init__(self, demo, port=8792, record=None, work=None, arms=1, viewer=False, initial=None):
        self.arms = ARMS[arms]
        self.viewer = viewer
        self.initial = initial
        self.demo, self.port, self.record = demo, port, record
        # in /tmp because macOS refuses socket paths over 104 characters, and its own temporary folder is long
        self.work = Path(work or tempfile.mkdtemp(prefix="sim-", dir="/tmp"))
        self.url = f"http://127.0.0.1:{port}"
        self.processes = []
        self.previous_robot = None

    def __enter__(self):
        # closing the terminal or killing this program must also stop the server and simulator
        for name in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(name, lambda *_: sys.exit(1))
        env = dict(os.environ, XDG_DATA_HOME=str(self.work / "data"), XDG_STATE_HOME=str(self.work / "state"))
        self.logs = open(self.work / "server.log", "w"), open(self.work / "sim.log", "w")
        self.processes.append(subprocess.Popen(
            [SERVER, "serve", "--local-only-no-remote-cameras", "--config", self.config(),
             "--configuration-directory", self.work / "configuration",
             "--work-directory", self.work, "--http-address", f"127.0.0.1:{self.port}",
             "--recordings-directory", self.work / "recordings",
             "--media-address", f"127.0.0.1:{self.port + 1000}"],
            stdout=self.logs[0], stderr=subprocess.STDOUT, cwd=ROOT / "third_party/rua", env=env,
            preexec_fn=die_with_parent))
        self.wait(lambda: (self.work / ".simulator-arms.json").exists() and all((self.work / f"{a}.json").exists() for a in self.arms))
        # On macOS mjpython keeps the main thread available for the native window.
        python = Path(sys.executable).with_name("mjpython") if self.viewer and sys.platform == "darwin" else sys.executable
        command = [python, ROOT / "sim/run.py", self.work, "--demo", self.demo]
        if self.initial:
            command += ["--initial", json.dumps(self.initial)]
        if self.viewer:
            command.append("--viewer")
        if self.record:
            command += ["--record", self.record]
        self.processes.append(subprocess.Popen(command, stdout=self.logs[1], stderr=subprocess.STDOUT, cwd=ROOT,
                                               preexec_fn=die_with_parent))
        self.wait(lambda: "simulated arm ready" in (self.work / "sim.log").read_text() and self.answers())
        # A cloud robot selected for the live viewer doesn't exist on the local server.
        self.previous_robot = os.environ.pop("RUA_ROBOT", None)
        os.environ["RUA_API_URL"] = self.url
        return self

    def config(self):
        """RUA reads its controllers from records in a configuration folder."""
        folder = self.work / "configuration/controllers"
        folder.mkdir(parents=True, exist_ok=True)
        arms = {a: {"source": "profile", "profile": PROFILES[len(self.arms)], "profile_arm": a} for a in self.arms}
        (folder / "main.json").write_text(json.dumps({
            "controller": "main", "revision": 1,
            "provisioning": {"deployment": {"mode": "simulator"}, "arms": arms}}))
        (folder / "generation").write_text("1")
        (self.work / "server.json").write_text(json.dumps({"files_directory": str(ROOT / "sim")}))
        return self.work / "server.json"

    def answers(self):
        try:
            urllib.request.urlopen(self.url + "/v1/robots", timeout=1).read()
            return True
        except OSError:
            return False

    def wait(self, ready, seconds=15):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if any(p.poll() is not None for p in self.processes):
                break
            if ready():
                return
            time.sleep(.1)
        self.__exit__()
        raise SystemExit(f"The simulator did not start. See {self.work}/server.log and sim.log")

    def __exit__(self, *exc):
        if self.previous_robot is not None:
            os.environ["RUA_ROBOT"] = self.previous_robot
        if self.viewer and exc and exc[0] is None:
            print("Close the MuJoCo window to exit.", flush=True)
            (self.work / "finished").touch()
            try:
                self.processes[-1].wait()
            except KeyboardInterrupt:
                pass
        for p in reversed(self.processes):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(8)
                except subprocess.TimeoutExpired:
                    p.kill()
