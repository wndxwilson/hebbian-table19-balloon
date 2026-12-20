"""The cup finder against rendered pictures where the true answer is known."""
import mujoco
import numpy as np
import pytest

from demos.cups import eyes
from demos.cups import layout as L
from demos.cups.scene import environment

ORDER = ("1F", "1C", "1N", "2F", "2N", "3C")


@pytest.fixture(scope="module")
def picture():
    model = mujoco.MjModel.from_xml_string(environment())
    data = mujoco.MjData(model)
    w, h = L.CAMERAS["overhead"][4:]
    renderer = mujoco.Renderer(model, h, w)

    def render(cups):
        for i in range(8):
            q = model.joint(f"cup{i}").qposadr[0]
            data.qpos[q:q + 3] = cups[i] if i < len(cups) else (0, 5 + i, 0)
            data.qpos[q + 3:q + 7] = [1, 0, 0, 0]
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, "overhead")
        return renderer.render()[:, :, ::-1].copy()
    yield render
    renderer.close()


def test_a_top_cup_far_off_centre_is_still_a_top_cup(picture):
    """Once misread as 2F, which made the robot take apart a finished pyramid."""
    off = {"1F": .002, "1C": .008, "1N": .003, "2F": .009, "2N": .010}
    for shift in (-.014, -.007, 0, .007, .014):
        cups = [np.array(L.SLOTS[s]) + [off.get(s, shift), 0, 0] for s in ORDER]
        assert eyes.look(picture(cups)).filled == set(ORDER)


@pytest.mark.parametrize("count", range(7))
def test_part_built_pyramids_are_seen_exactly(picture, count):
    """Every cup up to 9 mm out of place, as the arm leaves them."""
    rng = np.random.default_rng(count)
    for _ in range(9):
        cups = [np.array(L.SLOTS[s]) + [rng.uniform(-.004, .009), rng.uniform(-.004, .004), 0] for s in ORDER[:count]]
        spare = [(*L.SUPPLY[i], 0) for i in range(8 - count)]
        scene = eyes.look(picture(cups + spare))
        assert scene.filled == set(ORDER[:count])
        assert len(scene.loose) == 8 - count and not scene.fallen
