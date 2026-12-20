"""Finds cups in the overhead picture. No AI: red cups, blue sticker on each cup's base.

A standing cup shows its sticker. A red blob with no sticker is a fallen cup, and fitting the
cup's outline to it tells which way it lies.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from so101 import camera

from . import layout as L

CAM = L.CAMERAS["overhead"]


@dataclass
class Scene:
    filled: set = field(default_factory=set)        # slots with a cup standing in them
    at: dict = field(default_factory=dict)          # slot -> (x, y) where its cup really stands, if clearly seen
    loose: list = field(default_factory=list)       # (x, y) of standing cups elsewhere
    fallen: list = field(default_factory=list)      # (x, y, heading) with heading from mouth to base


def circle(r, z, n=20):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.column_stack([r * np.cos(t), r * np.sin(t), np.full(n, z)])


CUP = np.vstack([circle(L.RIM_D / 2, 0), circle(L.BASE_D / 2, L.CUP_H)])


def outline(points):
    return cv2.convexHull(np.array([camera.project(CAM, p) for p in points], np.float32)).astype(np.int32)


def standing_outline(x, y, z=0.0):
    return outline(CUP + [x, y, z])


def lying_points(x, y, heading):
    """A cup on its side, centred at (x, y), its base pointing along heading."""
    tilt = np.arctan2((L.RIM_D - L.BASE_D) / 2, L.CUP_H)
    a = np.array([np.cos(tilt) * np.cos(heading), np.cos(tilt) * np.sin(heading), -np.sin(tilt)])
    side = np.array([-np.sin(heading), np.cos(heading), 0])
    up = np.cross(a, side) * np.sign(np.cross(a, side)[2])
    p = CUP - [0, 0, L.CUP_H / 2]
    return np.array([x, y, .0295]) + p[:, :1] * side + p[:, 1:2] * up + p[:, 2:] * a


def masks(img):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    red = ((h < 9) | (h > 170)) & (s > 120) & (v > 45)
    blue = (h > 105) & (h < 130) & (s > 150) & (v > 60)
    return red.astype(np.uint8), blue.astype(np.uint8)


def overlap(a, b):
    return (a & b).sum() / max((a | b).sum(), 1)


def fit_fallen(blob):
    """Best lying pose for a red blob, or None if it doesn't look like a cup on its side."""
    m = cv2.moments(blob, True)
    centre = np.array([m["m10"], m["m01"]]) / m["m00"]
    x0, y0 = camera.unproject(CAM, centre, .03)[:2]

    def score(x, y, th):
        canvas = np.zeros_like(blob)
        cv2.fillConvexPoly(canvas, outline(lying_points(x, y, th)), 1)
        return overlap(canvas, blob)
    best = max((score(x0, y0, th), x0, y0, th) for th in np.arange(0, 2 * np.pi, np.pi / 12))
    for step, turn in ((.006, .13), (.003, .06), (.0015, .03)):
        _, x, y, th = best
        best = max([best] + [(score(x + i * step, y + j * step, th + k * turn), x + i * step, y + j * step, th + k * turn)
                             for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)])
    return best if best[0] > .72 else None


def look(img):
    red, blue = masks(img)
    scene = Scene()
    f = camera.axes(CAM)[3]
    cam_z = CAM[0][2]
    n, labels, stats, centres = cv2.connectedComponentsWithStats(blue)
    taken = []
    for i in range(1, n):
        area = stats[i, cv2.CC_STAT_AREA]
        if area < 90:
            continue
        options, partial = [], False
        for slot, (x, y, z) in L.SLOTS.items():
            miss = np.linalg.norm(camera.unproject(CAM, centres[i], z + L.CUP_H)[:2] - (x, y))
            full = np.pi * (f * L.STICKER_R / (cam_z - z - L.CUP_H)) ** 2
            # An upper cup's sticker is never hidden and looks a fifth bigger than one a layer below, so a
            # smaller patch in its place is a lower cup.
            # A bottom cup further out than 12 mm can't carry the next layer: report it as loose, to be redone.
            if miss < (.020 if z else .012) and (.88 if z else .25) * full < area < 1.12 * full:
                options.append((miss, slot))
            partial |= miss < .020 and area < .9 * full      # a pyramid cup half hidden by another: not a spare
        if options:
            slot = min(options)[1]
            scene.filled.add(slot)
            top = L.SLOTS[slot][2] + L.CUP_H
            if area > .8 * np.pi * (f * L.STICKER_R / (cam_z - top)) ** 2:
                scene.at[slot] = camera.unproject(CAM, centres[i], top)[:2]
        elif not partial and area > .5 * np.pi * (f * L.STICKER_R / (cam_z - L.CUP_H)) ** 2:
            scene.loose.append(tuple(camera.unproject(CAM, centres[i], L.CUP_H)[:2]))
        taken.append(i)
    # an upper cup hides the stickers of the cups holding it up
    for slot in ("3C", "2F", "2N"):
        if slot in scene.filled:
            scene.filled.update(L.SUPPORTS[slot])

    rest = red | blue
    for x, y, z in [L.SLOTS[s] for s in scene.filled] + [(x, y, 0) for x, y in scene.loose]:
        hide = np.zeros_like(rest)
        cv2.fillConvexPoly(hide, standing_outline(x, y, z), 1)
        rest[cv2.dilate(hide, np.ones((9, 9), np.uint8)) > 0] = 0
    rest = cv2.morphologyEx(rest, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(rest)
    for i in range(1, n):
        if stats[i, cv2.CC_STAT_AREA] > 900:
            fit = fit_fallen((labels == i).astype(np.uint8))
            if fit:
                scene.fallen.append(fit[1:])
    return scene


def slot_crop(img, slot, half=48):
    """The part of the overhead picture centred on where this slot's cup top would be."""
    x, y, z = L.SLOTS[slot]
    u, v = camera.project(CAM, (x, y, z + L.CUP_H)).astype(int)
    return cv2.resize(img[max(v - half, 0):v + half, max(u - half, 0):u + half], (384, 384), interpolation=cv2.INTER_CUBIC)
