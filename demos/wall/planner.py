"""Which skill to use with what still works, and which way to push the block around the wall."""
import itertools

import numpy as np

from . import layout as L

SLIDE = L.SIZE / 2 + .003           # the block's middle may pass this close to the wall
ROOM = .035                         # but the path turns corners this far from the wall's far end


def choose(abilities):
    """The next skill, best first. None if nothing can work."""
    if "grip" in abilities:
        return "pick_and_place"
    if "push" in abilities:
        return "push"
    return None


def hits_wall(a, b, margin):
    """Does the straight line from a to b come within `margin` of the wall?"""
    a, b = np.array(a[:2], float), np.array(b[:2], float)
    half = np.array([L.WALL_LENGTH, L.WALL_THICK]) / 2 + margin
    for t in np.linspace(0, 1, 60):
        if np.all(np.abs(a + t * (b - a) - [L.WALL_X, 0]) < half):
            return True
    return False


def push_paths(block, goal=L.GOAL):
    """Every sensible route for the block to the goal as straight pushes, shortest first. Each is a list of points.
    Only around the wall's far end: the near end is too close to the arm's base."""
    far = L.WALL_X + L.WALL_LENGTH / 2 + ROOM
    middles = [(far, y) for y in (block[1], L.BLOCK[1], L.GOAL[1])]
    found = []
    for n in range(4):
        for middle in itertools.permutations(middles, n):
            path = [tuple(block[:2]), *middle, tuple(goal)]
            steps = [np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in itertools.pairwise(path)]
            if min(steps) < .004 or any(hits_wall(a, b, SLIDE) for a, b in itertools.pairwise(path)):
                continue
            found.append((sum(steps) + .05 * len(steps), path))
    return [path for _, path in sorted(found)]


def push_route(block, push_poses):
    """The shortest route whose every push the arm can make, and the poses for its first push. (None, None) if none.
    `push_poses(a, b)` gives the poses for one push, or None."""
    known = {}
    for path in push_paths(block):
        for pair in itertools.pairwise(path):
            if pair not in known:
                known[pair] = push_poses(*pair)
            if not known[pair]:
                break
        else:
            return path[1:], known[path[0], path[1]]
    return None, None
