"""Which skill to use with what still works, and which way to push the block around the wall."""
import itertools

import numpy as np

from . import layout as L

SLIDE = L.SIZE / 2 + .003           # the block's middle may pass this close to the wall


def available_skills(abilities):
    skills = {"clear_end", "cross_gap", "push_to_goal"} if "push" in abilities else set()
    if "grip" in abilities:
        skills.add("pick_and_place")
    return skills


def choose(abilities):
    """Offline fallback only. None if nothing can work."""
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
        if np.all(np.abs(a + t * (b - a) - L.WALL) < half):
            return True
    return False


def push_target(skill, block):
    """Resolve a single requested skill against the measured cube and calibrated fixtures."""
    x, y = block[:2]
    far = L.TURN_X
    if skill == "clear_end" and x < far:
        target = (far, y)
    elif skill == "cross_gap" and x >= far - L.VISION_TOLERANCE:
        target = (max(x, far), L.GOAL[1])
    elif skill == "push_to_goal":
        target = L.GOAL
    else:
        return None
    if np.hypot(target[0] - x, target[1] - y) < L.MIN_PUSH or hits_wall(block, target, SLIDE):
        return None
    return target


def push_paths(block, goal=L.GOAL, *, margin=SLIDE):
    """Every sensible route for the block to the goal as straight pushes, shortest first. Each is a list of points.
    Only around the wall's far end: the near end is too close to the arm's base."""
    other_side = 2 * L.WALL_Y - goal[1]
    middles = [(L.TURN_X, y) for y in dict.fromkeys((block[1], other_side, goal[1]))]
    found = []
    for n in range(4):
        for middle in itertools.permutations(middles, n):
            path = [tuple(block[:2]), *middle, tuple(goal)]
            steps = [np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in itertools.pairwise(path)]
            if min(steps) < L.MIN_PUSH or any(hits_wall(a, b, margin) for a, b in itertools.pairwise(path)):
                continue
            found.append((sum(steps) + .05 * len(steps), path))
    return [path for _, path in sorted(found)]


def push_route(block, push_poses, *, goal=L.GOAL, margin=SLIDE):
    """The shortest route whose every push the arm can make, and the poses for its first push. (None, None) if none.
    `push_poses(a, b)` gives the poses for one push, or None."""
    known = {}
    for path in push_paths(block, goal=goal, margin=margin):
        for pair in itertools.pairwise(path):
            if pair not in known:
                known[pair] = push_poses(*pair)
            if not known[pair]:
                break
        else:
            return path[1:], known[path[0], path[1]]
    return None, None
