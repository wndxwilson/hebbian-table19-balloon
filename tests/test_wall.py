"""The wall demo: routes around the wall, and poses the arm can really reach without touching it."""
import itertools

import numpy as np
import pytest

from demos.wall import layout as L
from demos.wall.planner import choose, hits_wall, push_route
from demos.wall.skills import Skills

SKILLS = Skills(robot=None)
CLOSE_BEHIND = [(.278, .03), (.28, .013)]        # dropped just beyond the wall: the arm stops and says so


def test_skill_follows_what_still_works():
    assert choose({"grip", "push"}) == "pick_and_place"
    assert choose({"push"}) == "push"
    assert choose(set()) is None


@pytest.mark.parametrize("block", [L.BLOCK, (.16, .03), (.185, -.04), (.17, .12), (.30, .06),
                                   (.295, .010), (.29, -.02),
                                   *(pytest.param(b, marks=pytest.mark.xfail(reason="no room for the finger yet")) for b in CLOSE_BEHIND)])
def test_a_dropped_block_can_be_pushed_to_the_goal(block):
    path, poses = push_route(block, SKILLS.push_poses)
    assert path and path[-1] == L.GOAL and poses, block
    for a, b in itertools.pairwise([block, *path]):
        assert not hits_wall(a, b, L.SIZE / 2)


def test_pick_and_place_passes_over_the_wall():
    here, there = SKILLS.pick_poses((*L.BLOCK, 0), L.GOAL)
    for t in np.linspace(0, 1, 20):
        q = here[0] + t * (there[0] - here[0])
        assert not SKILLS.bumps_wall(q, .3)
        assert SKILLS.ik.fk(q, L.SIZE / 2)[0][2] - L.GRIP_UP - L.SIZE / 2 > L.WALL_HEIGHT + .01
