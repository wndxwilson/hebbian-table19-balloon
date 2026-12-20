"""Pick planning and camera refusals, without a robot or an API key."""
import asyncio
from unittest.mock import AsyncMock, Mock

import numpy as np
import pytest

from agent import decision, eyes, layout as L, orchestrator, skills
from so101 import camera


def test_pick_logs_skipped_checks_and_rejects_blocked_carry(monkeypatch, capsys):
    monkeypatch.setattr(skills, "PITCHES", np.radians([88, 84, 80, 76]))
    poses = [1, 2, 3]
    monkeypatch.setattr(skills, "grasp_box", Mock(side_effect=[None, poses, poses, poses, poses, poses]))
    arm = Mock()
    arm.clear_path.side_effect = [False, True, True, False]
    assert skills.Skills.pick_poses(arm, (*L.BLOCK, 0), L.GOAL) is None
    assert capsys.readouterr().out.splitlines() == [
        "pick_poses pitch=84 block=FAIL goal=ok clear_pick=- clear_place=- clear_carry=-",
        "pick_poses pitch=80 block=ok goal=ok clear_pick=FAIL clear_place=- clear_carry=-",
        "pick_poses pitch=76 block=ok goal=ok clear_pick=ok clear_place=ok clear_carry=FAIL",
        "pick_poses: no pitch passed",
    ]


def report(**changes):
    """Project a scripted decision into the same crop as the model sees."""
    def point(xy, height):
        pixel = camera.project(eyes.CAM, (*xy, height))
        scale = eyes.VIEW_PIXELS / (2 * eyes._HALF)
        u, v = (pixel - eyes._CENTRE + eyes._HALF + .5) * scale - .5
        return decision.Point(x=round(u), y=round(v))

    return decision.Decision(skill="pick_and_place", reason="test",
                             block=point(changes.get("block", L.BLOCK), L.SIZE),
                             wall=point(changes.get("wall", L.WALL), L.WALL_HEIGHT),
                             goal=point(changes.get("goal", L.GOAL), 0))


def overhead(radius=10):
    width, height = eyes.CAM[4:]
    frame = np.zeros((height, width, 3), np.uint8)
    u, v = np.rint(camera.project(eyes.CAM, (*L.BLOCK, L.SIZE))).astype(int)
    frame[v-radius:v+radius+1, u-radius:u+radius+1, 2] = 255
    return frame


@pytest.mark.parametrize("name, position", [("wall", L.WALL), ("goal", L.GOAL), ("block", L.BLOCK)])
def test_rejected_centre_names_the_object_and_distance(name, position):
    reasons = []
    choice = report(**{name: np.add(position, (.023, 0))})
    assert eyes.confirm_scene(overhead(), choice, reject=reasons.append) is None
    assert len(reasons) == 1 and name in reasons[0] and "mm exceeds 18 mm" in reasons[0]


def test_rejects_small_red_blob_but_accepts_cube():
    reasons = []
    assert eyes.confirm_scene(overhead(2), report(), reject=reasons.append) is None
    assert "blob area 25 px" in reasons[0]
    assert np.allclose(eyes.confirm_scene(overhead(), report())[:2], L.BLOCK, atol=.001)


def test_bad_wall_feedback_reaches_next_decision_without_a_pick(monkeypatch, tmp_path):
    decide = AsyncMock(return_value=report(wall=np.add(L.WALL, (.023, 0))))
    monkeypatch.setattr(decision, "decide", decide)
    monkeypatch.setattr(decision, "encode_views", Mock(return_value={}))
    arm = AsyncMock()
    arm.opening.return_value = L.OPEN
    rua = Mock(robots=[arm, arm], image=AsyncMock(return_value=overhead()))
    actions = Mock(out_of_view=AsyncMock())
    monkeypatch.setattr(orchestrator, "Skills", Mock(return_value=actions))
    controller = orchestrator.Orchestrator(rua, tmp_path, Mock(), client=object())
    assert not asyncio.run(controller.run())
    actions.out_of_view.assert_awaited_once()
    actions.pick_poses.assert_not_called()
    assert decide.await_count == orchestrator.MAX_OBSERVATIONS
    feedback = decide.await_args_list[1].args[-1]
    assert "wall offset" in feedback and any(feedback in line for line in controller.log)
