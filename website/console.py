"""Table 19's local judge console. Run with pixi run console [--headless]."""
import argparse
import gzip
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from contextlib import suppress
from dataclasses import dataclass, field
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from demos.wall import layout
from sim.link import SimLink
from website.assets import CACHE, prepare

STREAM_TIMEOUT = 2.0


def table():
    angle = layout.facing(*layout.BLOCK) / 2
    return dict(size=layout.SIZE, goal=layout.GOAL, goalSize=layout.GOAL_SIZE, wallX=layout.WALL_X,
                wall=[layout.WALL_LENGTH, layout.WALL_THICK, layout.WALL_HEIGHT],
                preview=dict(joints=layout.VIEWER_PREVIEW, position=[*layout.BLOCK, layout.SIZE / 2],
                             quat=[math.cos(angle), 0, 0, math.sin(angle)]))


STAMP = re.compile(r"^\s*\d+\.\d+s\s+(.+)$")
RESULT = re.compile(
    r"RESULT (GOOD|BAD) said (?:True|False), really inside (True|False), (\d+)s, "
    r"skills \[[^\]]*\], wall touched (\d+(?:\.\d+)?)s, block \[[^\]]+\]"
)


def messages(lines):
    return [m[1] for line in lines if (m := STAMP.match(line))]


def score(run):
    """Only the child can issue a verdict. A skill attempt alone is not a change of plan."""
    verdict, inside, seconds, wall = run.result or ("UNSCORED", None, None, None)
    delivery = {"none": "No", "unknown": "Unknown", "confirmed": "Yes"}[run.break_state]
    noticed = replanned = "—" if delivery == "No" else "Unknown"
    recovered = False
    events = messages(run.log)
    complete = (len(events) == len(run.log) and events and events[0].startswith("goal:")
                and events[-1].startswith(("STOP:", "DONE:")))
    if delivery == "Yes" and complete and run.log[:len(run.before)] == run.before:
        noticed = replanned = "No"
        dead = after_notice = False
        for event in events[len(run.before):]:
            if event.startswith("noticed:"):
                noticed = "Yes"
            elif event.startswith("the gripper is dead:"):
                dead = True
                after_notice = noticed == "Yes"
            elif dead and event.startswith("plan: push it around the wall"):
                replanned = "Yes"
                recovered = run.mode == "sabotage" and after_notice and verdict == "GOOD"
                break
    return {
        "run_id": run.id, "mode": run.mode, "break": delivery, "noticed": noticed, "replanned": replanned,
        "in_goal": {"True": "Yes", "False": "No", None: None}[inside], "wall": wall, "time": seconds,
        "verdict": verdict, "recovered": recovered,
    }


@dataclass
class Run:
    mode: str
    id: str = field(default_factory=lambda: "run-" + uuid.uuid4().hex)
    work: Path | None = None
    child: subprocess.Popen | None = None
    headline: str = ""
    log: list = field(default_factory=list)
    stdout: list = field(default_factory=list)
    before: list = field(default_factory=list)
    break_state: str = "none"
    result: tuple | None = None
    exited: bool = False
    saved: bool = False

    def read_status(self):
        if self.work is None or self.exited:
            return
        try:
            data = json.loads((self.work / "status.json").read_text())
        except (ValueError, OSError):
            return  # Harness.say may be partway through writing the file.
        if not isinstance(data, dict):
            return
        headline, log = data.get("headline"), data.get("log")
        if (isinstance(headline, str) and re.fullmatch(r"grip: (OK|BROKEN)\s+push: (OK|BROKEN)", headline)
                and isinstance(log, list) and log and all(isinstance(line, str) and STAMP.match(line) for line in log)
                and log[:len(self.log)] == self.log):
            self.headline, self.log = headline, log

    @property
    def phase(self):
        if self.exited and self.saved:
            return "finished" if self.result else "error"
        if self.result or self.exited or any(s.startswith(("DONE:", "STOP:")) for s in messages(self.log + self.stdout)):
            return "finishing"
        if self.headline and (self.work / "sim.ctl.sock").is_socket():
            return "live"
        return "starting"

    def can_break(self):
        return (self.mode == "sabotage" and self.break_state == "none" and self.phase == "live"
                and self.child is not None and self.child.poll() is None)


class Console:
    def __init__(self, viewer=True, path=HERE / "scoreboard.json"):
        self.lock = threading.Lock()
        self.path, self.viewer = path, viewer
        self.run = self.worker = None
        self.stopping = self.unsaved = False
        try:
            self.rows = json.loads(path.read_text())
        except FileNotFoundError:
            self.rows = []

    def can_break(self, run):
        if not run or not run.can_break():
            return False
        if self.viewer:
            return True  # The native MuJoCo window does not use either web stream.
        cutoff = time.time() - STREAM_TIMEOUT
        try:
            return all((run.work / file).stat().st_mtime >= cutoff for file in ("side.jpg", "poses.jsonl"))
        except OSError:
            return False

    def status(self):
        with self.lock:
            run = self.run
            if run:
                run.read_status()
            return dict(run_id=run.id if run else None, mode=run.mode if run else None,
                        phase=run.phase if run else "idle", can_break=self.can_break(run),
                        break_state=run.break_state if run else "none", headline=run.headline if run else "",
                        log=run.log if run else [], scoreboard=self.rows, unsaved=self.unsaved,
                        verdict=run.result[0] if run and run.result else None,
                        close_viewer=bool(self.viewer and run and run.result and not run.exited),
                        totals=dict(trials=len(self.rows), recovered=sum(r["recovered"] for r in self.rows),
                                    human_interventions=0))

    def start(self, mode):
        if mode not in ("control", "sabotage"):
            return 400, {"error": "Invalid mode"}
        with self.lock:
            if self.stopping or (self.run and not (self.run.exited and self.run.saved)):
                return 409, {"error": "Run in progress"}
            self.run = run = Run(mode)
            self.worker = threading.Thread(target=self.watch, args=(run,))
            self.worker.start()
            return 202, {"run_id": run.id}

    def launch(self):
        return subprocess.Popen(
            ["pixi", "run", "wall"] + (["--viewer"] if self.viewer else []),
            cwd=ROOT, env=dict(os.environ, WALL_REPORT_WORK="1", SIM_VIEWER_DATA="0" if self.viewer else "1"),
            stdout=subprocess.PIPE,
            text=True, errors="replace", start_new_session=True)

    def feed(self, run_id):
        """Read bytes and timestamp from the same inode even as the producer replaces it."""
        with self.lock:
            run = self.run
            if not run or run.id != run_id:
                return 404, b"", {}
            work = run.work
        if not work:
            return 204, b"", {}
        try:
            with (work / "side.jpg").open("rb") as frame:
                stamp = os.fstat(frame.fileno()).st_mtime_ns
                jpeg = frame.read()
        except OSError:
            return 204, b"", {}
        with self.lock:
            if self.run is not run:
                return 404, b"", {}
        age = max(0, (time.time_ns() - stamp) // 1_000_000)
        return 200, jpeg, {"X-Frame-Id": str(stamp), "X-Frame-Age-Ms": str(age)}

    def poses(self, run_id, after):
        """Read a bounded tail outside the command lock. Never connect a spectator to the robot."""
        with self.lock:
            if not self.run or self.run.id != run_id or not self.run.work:
                return []
            work = self.run.work
        try:
            with (work / "poses.jsonl").open("rb") as stream:
                start = max(0, stream.seek(0, os.SEEK_END) - 8192)
                stream.seek(start)
                lines = stream.read().split(b"\n")[int(start > 0):-1]  # complete records only
        except OSError:
            return []
        frames = []
        for line in lines[-16:]:
            with suppress(ValueError):
                frame = json.loads(line)
                if frame["t"] > after:
                    frames.append(frame)
        return frames

    def watch(self, run):
        try:
            with self.lock:
                if self.stopping:
                    return
                run.child = self.launch()
            with run.child.stdout as stream:
                for line in stream:
                    line = line.rstrip()
                    with self.lock:
                        if line.startswith("SIM_WORK ") and not run.work:
                            run.work = Path(line.removeprefix("SIM_WORK "))
                        elif STAMP.match(line):
                            run.stdout.append(line)
                        elif result := RESULT.fullmatch(line):
                            run.result = result.groups()
                            self.record(run)
            run.child.wait()
        except OSError as error:
            print(f"Wall demo launch failed: {error}", file=sys.stderr)
        finally:
            with self.lock:
                run.read_status()
                run.exited = True
                self.record(run)

    def record(self, run):
        """Called under the lock, on result, child exit and resolution of a pending break."""
        if run.saved or run.break_state == "pending" or not (run.result or run.exited):
            return
        run.read_status()
        if len(run.stdout) > len(run.log):
            run.log = run.stdout.copy()
        self.rows = [dict(number=len(self.rows) + 1, **score(run)), *self.rows]
        run.saved = True
        tmp = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", dir=self.path.parent, delete=False) as tmp:
                json.dump(self.rows, tmp, indent=2)
            os.replace(tmp.name, self.path)
            self.unsaved = False
        except OSError as error:
            self.unsaved = True
            if tmp:
                with suppress(OSError):
                    Path(tmp.name).unlink()
            print(f"Scoreboard not saved: {error}", file=sys.stderr)

    def request_break(self, run_id):
        with self.lock:
            run = self.run
            if self.stopping or not run or run.id != run_id:
                return 409, {"error": "Stale run"}
            run.read_status()
            if not self.can_break(run):
                return 409, {"error": "Break unavailable"}
            run.break_state = "pending"
            run.before = max(run.log, run.stdout, key=len).copy()
        confirmed = False
        try:
            link = SimLink(run.work)
            try:
                reply = link("break")
                confirmed = isinstance(reply, dict) and "block" in reply and "time" in reply
            finally:
                link.socket.close()
                Path(link.mine).unlink(missing_ok=True)
        except (OSError, ValueError) as error:
            print(f"Simulator link: {error}", file=sys.stderr)
        with self.lock:
            run.break_state = "confirmed" if confirmed else "unknown"
            self.record(run)
            return (200 if confirmed else 504), {"break_state": run.break_state}

    def close(self):
        with self.lock:
            self.stopping = True
            proc = self.run and self.run.child
        if proc and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            except ProcessLookupError:
                pass
        if self.worker:
            self.worker.join()


@lru_cache(maxsize=48)
def compressed(path):
    return gzip.compress(path.read_bytes(), compresslevel=3)


class Handler(BaseHTTPRequestHandler):
    timeout = 8  # Bound idle browser preconnections during shutdown.

    def respond(self, status, data, kind="text/html", encoded=False, cache=False, headers=None):
        if not isinstance(data, bytes):
            data, kind = json.dumps(data).encode(), "application/json"
        self.send_response(status)
        self.send_header("Content-Type", kind + ("; charset=utf-8" if kind.startswith("text/") else ""))
        if status != 204:
            self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "private, max-age=86400" if cache else "no-store")
        if cache:
            self.send_header("Vary", "Accept-Encoding")
        if encoded:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("X-Frame-Options", "SAMEORIGIN")
        for key, value in (headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        with suppress(BrokenPipeError, ConnectionResetError):
            self.wfile.write(data)

    def do_GET(self):
        path, query = urlsplit(self.path)[2:4]
        if path == "/":
            page = (HERE / ("desktop.html" if self.server.console.viewer else "index.html")).read_bytes()
            if not self.server.console.viewer:
                page = page.replace(b'<!-- viewer -->', (HERE / "viewer.html").read_bytes())
            self.respond(200, page)
        elif path == "/api/status":
            self.respond(200, self.server.console.status())
        elif self.server.console.viewer:
            self.respond(404, {})
        elif path == "/api/scene":
            self.respond(200, table())
        elif path == "/api/feed.jpg":
            run_id = parse_qs(query).get("run", [None])[0]
            status, jpeg, headers = self.server.console.feed(run_id)
            self.respond(status, jpeg, "image/jpeg", headers=headers)
        elif path == "/api/poses":
            params = parse_qs(query)
            try:
                after = float(params.get("after", ["-1"])[0])
            except ValueError:
                return self.respond(400, {})
            self.respond(200, self.server.console.poses(params.get("run", [None])[0], after))
        elif path in ("/wall-view.js", "/wall-view.css", "/arm.js", "/canvas-view.js"):
            folder = ROOT / "website/public" if path == "/arm.js" else HERE
            kind = "text/css" if path.endswith(".css") else "text/javascript"
            self.respond(200, (folder / path[1:]).read_bytes(), kind)
        elif path.startswith("/assets/"):
            asset = (CACHE / path.removeprefix("/assets/")).resolve()
            if not asset.is_relative_to(CACHE) or asset.suffix not in (".js", ".stl", ".urdf") or not asset.is_file():
                return self.respond(404, {})
            kind = "text/javascript" if asset.suffix == ".js" else "application/octet-stream"
            encoded = "gzip" in self.headers.get("Accept-Encoding", "")
            self.respond(200, compressed(asset) if encoded else asset.read_bytes(), kind, encoded, cache=True)
        else:
            self.respond(404, {})

    def do_POST(self):
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 1024 or self.headers.get_content_type() != "application/json":
                raise ValueError
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError
        except ValueError:
            self.respond(400, {"error": "Invalid request"})
            return
        if self.path == "/api/start":
            self.respond(*self.server.console.start(body.get("mode")))
        elif self.path == "/api/break":
            self.respond(*self.server.console.request_break(body.get("run_id")))
        else:
            self.respond(404, {})

    def log_request(self, code="-", size="-"):
        if not self.path.startswith(("/api/status", "/api/poses", "/api/feed.jpg")):
            super().log_request(code, size)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true", help="show the SO-101 in the browser without a MuJoCo window")
    args = parser.parse_args()
    if args.headless:
        prepare()
    with ThreadingHTTPServer(("127.0.0.1", 8801), Handler) as server:
        server.console = Console(viewer=not args.headless)
        server.daemon_threads = False
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, lambda *_: sys.exit(0))
        print("Table 19 — http://127.0.0.1:8801", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.console.close()
