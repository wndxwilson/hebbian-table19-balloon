"""Everything measured with a ruler. Metres, in the first arm's base frame: +X forward, +Y left, table at Z=0.

Change the cup numbers to match your real cups before touching anything else.
"""
import numpy as np

# 7 oz / 200 ml plastic cup, used mouth-down, with a blue sticker on its base.
RIM_D, BASE_D, CUP_H = 0.070, 0.048, 0.080
CUP_MASS = 0.006
STICKER_R = 0.015
GRASP_H = 0.057                      # the jaws hold a cup this far above its rim. Lower lets cups slip out: at 48 mm
                                     # the simulator lost 3 of 12 on the way to the pyramid, from 54 mm up none
GRASP_R = RIM_D / 2 - (RIM_D - BASE_D) / 2 * GRASP_H / CUP_H
# A held cup sits a little further out than the hand and leans about 10 degrees, so aim the hand this much
# short. On the table, pressing down straightens the cup and slides it further out than on top of others.
# Measure on the real arm: place a cup and see how far past its spot it lands.
SLIP = 0.011
SLIP_STACKED = 0.010

PAN_X = 0.0388                       # shoulder pan axis, ahead of the base origin
PYRAMID_X = 0.30                     # centre of the pyramid, straight ahead of the arm
SPACING = 0.078                      # between neighbouring cups in a row
S = SPACING
SLOTS = {                            # layer + Near / Centre / Far; position of the cup's rim
    "1F": (PYRAMID_X + S, 0, 0), "1C": (PYRAMID_X, 0, 0), "1N": (PYRAMID_X - S, 0, 0),
    "2F": (PYRAMID_X + S / 2, 0, CUP_H), "2N": (PYRAMID_X - S / 2, 0, CUP_H),
    "3C": (PYRAMID_X, 0, 2 * CUP_H),
}
SUPPORTS = {"2F": ("1F", "1C"), "2N": ("1C", "1N"), "3C": ("2F", "2N")}
GOALS = {
    "3-2-1": ("1F", "1C", "1N", "2F", "2N", "3C"),
    "3-2": ("1F", "1C", "1N", "2F", "2N"),
    "2-1": ("1C", "1N", "2N"),
    "3": ("1F", "1C", "1N"),
}


def polar(r, degrees):
    a = np.radians(degrees)
    return float(PAN_X + r * np.cos(a)), float(r * np.sin(a))


SUPPLY = [polar(0.30, a) for a in (62, 81, 100, -62, -81, -100)] + [polar(0.20, 80), polar(0.20, -80)]
RING = SUPPLY[:6]                    # with two arms each has these six; spots are in its own base frame
STAND = [polar(0.37, 42), polar(0.37, -42)]      # where a fallen cup is stood back up
ASIDE = [polar(0.36, a) for a in (75, -75, 100, -100, 60, -60)]   # where a fallen cup is dropped if it can't be stood up

# Where each arm's base is: x, y and which way it faces. The pyramid is halfway between two arms.
# With real arms, measure the second base carefully: an error here moves every cup that arm places.
BASES = {"arm": (0, 0, 0), "left": (0, 0, 0), "right": (2 * PYRAMID_X, 0, np.pi)}


def to_world(arm, p):
    """A point in an arm's base frame, seen from the first arm's base."""
    x, y, yaw = BASES[arm]
    c, s = np.cos(yaw), np.sin(yaw)
    return (float(x + c * p[0] - s * p[1]), float(y + s * p[0] + c * p[1]), *p[2:])


def to_arm(arm, p):
    x, y, yaw = BASES[arm]
    c, s = np.cos(yaw), np.sin(yaw)
    return (float(c * (p[0] - x) + s * (p[1] - y)), float(-s * (p[0] - x) + c * (p[1] - y)), *p[2:])


def supply(arms=("arm",)):
    """Every supply spot, in the first arm's frame."""
    return SUPPLY if len(arms) == 1 else [to_world(a, p) for a in arms for p in RING]


# Cameras: position, look-at point, image up, vertical field of view (degrees), width, height
CAMERAS = {
    "overhead": ((PYRAMID_X, 0, 0.95), (PYRAMID_X, 0, 0), (1, 0, 0), 50, 960, 720),
    "front": ((PYRAMID_X, -0.75, 0.20), (PYRAMID_X, 0, 0.11), (0, 0, 1), 30, 640, 480),
    "hero": ((0.86, -0.66, 0.50), (0.20, 0, 0.06), (0, 0, 1), 42, 1280, 720),
    "pair": ((0.30, -1.02, 0.62), (0.30, 0, 0.07), (0, 0, 1), 40, 1280, 720),
}
