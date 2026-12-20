"""The browser spectator follows one simulation, including across a page reload."""
import json
import os
import threading
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from unittest.mock import Mock

from website.console import Console, Handler, Run, table
from demos.wall import layout


def test_pose_stream_ignores_old_runs_and_incomplete_writes(tmp_path):
    app = Console(viewer=False, path=tmp_path / "board.json")
    app.run = Run("sabotage", work=tmp_path)
    assert app.poses(app.run.id, -1) == []
    pose = table()["preview"]
    frame = dict(t=.08, **pose)
    stream = tmp_path / "poses.jsonl"
    stream.write_text(json.dumps(dict(t=.04, **pose)) + "\n" + json.dumps(frame) + '\n{"t":')
    assert app.poses("previous-run", -1) == []
    assert app.poses(app.run.id, .04) == [json.loads(json.dumps(frame))]
    assert app.poses(app.run.id, .08) == []


def test_viewer_reloads_latest_pose_after_exit(tmp_path):
    app = Console(viewer=False, path=tmp_path / "board.json")
    app.run = Run("control", work=tmp_path, exited=True, saved=True)
    pose = table()["preview"]
    assert len(pose["joints"]) == len(layout.VIEWER_JOINTS) == 6
    assert pose["position"] == [*layout.BLOCK, layout.SIZE / 2]
    with (tmp_path / "poses.jsonl").open("w") as stream:
        for tick in range(500):
            print(json.dumps(dict(t=tick, **pose)), file=stream)
    frames = app.poses(app.run.id, -1)
    assert [f["t"] for f in frames] == list(range(484, 500))


def test_feed_only_serves_the_current_run_and_marks_repeated_frames(tmp_path):
    app = Console(viewer=False, path=tmp_path / "board.json")
    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        server.console = app
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()

        def get(rid):
            conn = HTTPConnection(*server.server_address, timeout=3)
            try:
                conn.request("GET", "/api/feed.jpg?run=" + rid)
                res = conn.getresponse()
                assert res.headers["Cache-Control"] == "no-store"
                return res.status, res.headers, res.read()
            finally:
                conn.close()

        try:
            assert get("unknown")[0] == 404
            app.run = run = Run("control")
            assert get(run.id)[0] == 204
            run.work = tmp_path
            (tmp_path / "side.tmp").write_bytes(b"unfinished")
            assert get(run.id)[0] == 204
            frame = tmp_path / "side.jpg"
            frame.write_bytes(b"complete")
            os.utime(frame, (1, 1))
            code, headers, body = get(run.id)
            assert code == 200 and body == b"complete" and headers["Content-Type"] == "image/jpeg"
            assert int(headers["X-Frame-Age-Ms"]) > 2000
            assert headers["X-Frame-Id"] == get(run.id)[1]["X-Frame-Id"]
            frame.touch()
            assert headers["X-Frame-Id"] != get(run.id)[1]["X-Frame-Id"]
            app.run = Run("sabotage")
            assert get(run.id)[0] == 404 and get(app.run.id)[0] == 204
        finally:
            server.shutdown()
            thread.join()


def test_only_one_break_across_tabs_and_only_with_fresh_streams(tmp_path, monkeypatch):
    app = Console(viewer=False, path=tmp_path / "board.json")
    app.run = run = Run("sabotage", work=tmp_path, child=Mock())
    run.child.poll.return_value = None
    monkeypatch.setattr(Run, "phase", property(lambda self: "live"))
    link = Mock(mine=tmp_path / "sender")
    started, release = threading.Event(), threading.Event()

    def send(command):
        started.set()
        assert release.wait(4)
        return {"time": 1, "block": []}

    link.side_effect = send
    monkeypatch.setattr("website.console.SimLink", lambda work: link)
    assert not app.status()["can_break"]
    for name in ("side.jpg", "poses.jsonl"):
        (tmp_path / name).touch()
    for name in ("side.jpg", "poses.jsonl"):
        os.utime(tmp_path / name, (1, 1))
        assert app.request_break(run.id)[0] == 409
        (tmp_path / name).touch()
    assert app.status()["can_break"]
    assert app.request_break("stale")[0] == 409
    with ThreadPoolExecutor(max_workers=1) as pool:
        first = pool.submit(app.request_break, run.id)
        assert started.wait(2)
        try:
            assert app.status()["break_state"] == "pending"
            assert app.request_break(run.id)[0] == 409
        finally:
            release.set()
        assert first.result() == (200, {"break_state": "confirmed"})
    assert not app.status()["can_break"]
    assert app.request_break(run.id)[0] == 409
    link.assert_called_once_with("break")


def test_desktop_mode_does_not_require_a_web_feed(tmp_path, monkeypatch):
    app = Console(viewer=True, path=tmp_path / "board.json")
    app.run = Run("sabotage", work=tmp_path, child=Mock())
    app.run.child.poll.return_value = None
    monkeypatch.setattr(Run, "phase", property(lambda self: "live"))
    assert app.status()["can_break"]


def test_sim_ignores_live_viewer_robot_and_restores_it(tmp_path, monkeypatch):
    from sim.start import Sim

    monkeypatch.setenv("RUA_ROBOT", "cloud-arm")
    monkeypatch.setenv("RUA_API_URL", "http://localhost")
    monkeypatch.setattr("sim.start.signal.signal", Mock())
    monkeypatch.setattr("sim.start.subprocess.Popen", Mock())
    monkeypatch.setattr(Sim, "wait", lambda self, ready: None)
    with Sim("demos.wall", work=tmp_path) as sim:
        assert os.environ["RUA_API_URL"] == sim.url
        assert "RUA_ROBOT" not in os.environ
    assert os.environ["RUA_ROBOT"] == "cloud-arm"
