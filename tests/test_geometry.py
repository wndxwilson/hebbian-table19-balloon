"""Run with: pixi run test"""
import numpy as np
import pytest

from demos.cups import layout as L
from demos.cups.skills import LYING_R, Skills
from so101.model import arm_model


@pytest.fixture(scope="module")
def skills():
    return Skills(None, arm_model())


def test_every_supply_cup_can_go_to_every_slot(skills):
    for spot in L.SUPPLY + L.STAND:
        for slot in L.SLOTS.values():
            assert skills.plan((*spot, 0), slot), (spot, slot)


def test_home_is_inside_the_joint_limits(skills):
    assert skills.tuck is not None and skills.ik.fk(skills.tuck, L.GRASP_R)[0][2] > .23     # passes over two layers


def test_a_fallen_cup_ends_up_mouth_down(skills):
    rng, reached = np.random.default_rng(0), 0
    for _ in range(40):
        x, y, h = rng.uniform(.18, .32), rng.uniform(-.15, .15), rng.uniform(0, 2 * np.pi)
        plan = skills.stand_plan(x, y, h, L.STAND)
        if plan:
            reached += 1
            (*_, grip), target = plan
            _, R = skills.ik.fk(grip, LYING_R)
            _, end = skills.ik.fk(target["grip"], LYING_R)
            assert (end @ (R.T @ [np.cos(h), np.sin(h), 0]))[2] > .99
    print("fallen cups within reach:", reached, "of 40")
    assert reached >= 20
