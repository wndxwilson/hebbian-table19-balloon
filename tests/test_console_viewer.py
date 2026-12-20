"""The browser spectator follows one simulation, including across a page reload."""
import json

from console.console import Console, Run, table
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
