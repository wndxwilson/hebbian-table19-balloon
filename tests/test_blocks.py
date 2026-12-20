"""18 blocks of 25 mm: they lie still, and the arms can reach every one."""
import mujoco
import numpy as np
import pytest

from demos.blocks import layout as L
from demos.blocks.pick import reach
from demos.blocks.scene import environment
from so101.ik import ArmIK
from so101.model import arm_model
from so101.robot import ARMS


@pytest.mark.parametrize("arms", ARMS.values())
def test_18_blocks_lie_still(arms):
    model = mujoco.MjModel.from_xml_string(environment(arms))
    data = mujoco.MjData(model)
    assert len(L.NAMES) == len(set(L.NAMES)) == len(L.starts(arms)) == 18
    for _ in range(1000):
        mujoco.mj_step(model, data)
    for name, at in zip(L.NAMES, L.starts(arms)):
        assert np.linalg.norm(data.body(name).xpos - at[:3]) < .001, name


@pytest.mark.parametrize("arms", ARMS.values())
def test_some_arm_reaches_every_block(arms):
    ik = ArmIK(arm_model())
    for name, at in zip(L.NAMES, L.starts(arms)):
        assert any(reach(ik, L.to_arm(a, at)) for a in arms), name


@pytest.mark.parametrize("turned", np.radians([0, 20, -35, 80]))
def test_jaws_are_square_to_the_block(turned):
    ik = ArmIK(arm_model())
    x, y, z, heading = L.starts()[1]
    jaws = ik.fk(reach(ik, (x, y, z, heading + turned))[2], L.SIZE / 2)[1][:, 0]
    off = np.arctan2(jaws[1], jaws[0]) - heading - turned
    assert abs((off + np.pi / 4) % (np.pi / 2) - np.pi / 4) < np.radians(6)
