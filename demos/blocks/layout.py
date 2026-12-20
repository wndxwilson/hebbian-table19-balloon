"""Every measurement of the block table. Metres, in the first arm's base frame: +X forward, +Y left, table at Z=0."""
import numpy as np

SIZE = 0.025                        # edge of a block
MASS = 0.010                        # about right for wood: weigh a real one
COLOURS = {"red": ".85 .12 .10", "green": ".10 .62 .25", "blue": ".10 .30 .85"}

CENTRE_X = 0.30                     # halfway between two arms that face each other 60 cm apart
PAN_X = 0.0388                      # shoulder pan axis, ahead of the base origin
# Nine blocks on a side: three arcs, every block turned to face its arm. That way the jaws stay level; blocks
# turned away from the arm tilt them, and then the pick often fails. The middle stays free to build or push in.
ARCS = (0.17, 0.225, 0.28)          # distance from the pan axis
ANGLES = (35, 55, 75)               # degrees to the side
NAMES = [f"{colour}{i}" for i in range(6) for colour in COLOURS]
GRIP_UP = 0.010                     # grip this far above a block's middle: any lower and the fingertips hit the table

BASES = {"arm": (0, 0, 0), "left": (0, 0, 0), "right": (2 * CENTRE_X, 0, np.pi)}    # as in sim/pair.toml


def starts(arms=("arm",)):
    """Where the blocks begin: (x, y, z, heading). One arm has nine on each side, two arms have nine each."""
    sides = [(arms[0], 1), (arms[0], -1)] if len(arms) == 1 else [(a, 1) for a in arms]
    spots = []
    for arm, side in sides:
        x, y, yaw = BASES[arm]
        for r in ARCS:
            for angle in np.radians(ANGLES) * side:
                px, py = PAN_X + r * np.cos(angle), r * np.sin(angle)
                spots.append((float(x + np.cos(yaw) * px - np.sin(yaw) * py),
                              float(y + np.sin(yaw) * px + np.cos(yaw) * py), SIZE / 2, float(yaw + angle)))
    return spots


def to_arm(arm, p):
    """A block's (x, y, z, heading), seen from an arm's own base."""
    x, y, yaw = BASES[arm]
    c, s = np.cos(yaw), np.sin(yaw)
    return float(c * (p[0] - x) + s * (p[1] - y)), float(-s * (p[0] - x) + c * (p[1] - y)), p[2], p[3] - yaw


# Cameras: position, look-at point, image up, vertical field of view (degrees), width, height
CAMERAS = {
    "overhead": ((CENTRE_X, 0, 0.95), (CENTRE_X, 0, 0), (1, 0, 0), 50, 960, 720),
    "hero": ((0.86, -0.66, 0.50), (0.22, 0, 0.03), (0, 0, 1), 42, 1280, 720),
    "pair": ((0.30, -1.02, 0.62), (0.30, 0, 0.04), (0, 0, 1), 40, 1280, 720),
}
