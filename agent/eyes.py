"""Calibrate OpenAI's image points and check them against the overhead camera."""
import cv2
import numpy as np

from so101 import camera

from . import layout as L

CAM = L.CAMERAS["overhead"]
VIEW_PIXELS = 1000
_CENTRE = np.rint(camera.project(CAM, (*L.VIEW_CENTRE, 0))).astype(int)
_HALF = round(camera.axes(CAM)[3] * L.VIEW_WIDTH / (2 * CAM[0][2]))


def agent_view(img):
    """A square of the table, with the far end of the wall towards the top."""
    u, v = _CENTRE
    return cv2.resize(img[v-_HALF:v+_HALF, u-_HALF:u+_HALF], (VIEW_PIXELS, VIEW_PIXELS))


def table_point(point, height):
    pixel = _CENTRE - _HALF + (np.array([point.x, point.y]) + .5) * (2 * _HALF / VIEW_PIXELS) - .5
    return camera.unproject(CAM, pixel, height)[:2]


def _within_tolerance(name, measured, expected, reject):
    offset = np.linalg.norm(measured - expected)
    if offset <= L.VISION_TOLERANCE:
        return True
    reject(f"{name} offset {offset * 1000:.1f} mm exceeds {L.VISION_TOLERANCE * 1000:g} mm")
    return False


def confirm_scene(img, decision, *, reject=print):
    """Refine the selected cube and check the fixed landmarks against the camera calibration."""
    missing = [name for name in ("block", "wall", "goal") if getattr(decision, name) is None]
    if missing:
        reject(f"missing centre for {', '.join(missing)}")
        return None
    if not _within_tolerance("wall", table_point(decision.wall, L.WALL_HEIGHT), L.WALL, reject):
        return None
    if not _within_tolerance("goal", table_point(decision.goal, 0), L.GOAL, reject):
        return None
    return find_block(img, table_point(decision.block, L.SIZE), reject=reject)


def find_block(img, near=None, *, reject=print):
    """Refine a vision detection to millimetres. Offline, search the whole frame."""
    h, s, v = cv2.split(cv2.cvtColor(img, cv2.COLOR_BGR2HSV))
    hue = ((h >= 16) & (h <= 36)) if L.DUAL else ((h < 9) | (h > 170))
    red = (hue & (s > 120) & (v > 45)).astype(np.uint8)
    if L.DUAL:
        # The gold servo housings are outside the shared pickup strip.
        u, w = camera.project(CAM, (*L.VIEW_CENTRE, L.SIZE))
        yy, xx = np.ogrid[:img.shape[0], :img.shape[1]]
        scale = camera.axes(CAM)[3] / (CAM[0][2] - L.SIZE)
        red[(abs(yy-w) > .04*scale) | (abs(xx-u) > .11*scale)] = 0
    if near is not None:
        u, v = camera.project(CAM, (*near, L.SIZE))
        radius = (L.VISION_TOLERANCE + L.SIZE) * camera.axes(CAM)[3] / (CAM[0][2] - L.SIZE)
        yy, xx = np.ogrid[:img.shape[0], :img.shape[1]]
        red[(xx - u)**2 + (yy - v)**2 > radius**2] = 0
    n, labels, stats, _ = cv2.connectedComponentsWithStats(red)
    if n < 2:
        reject("no red block visible" if near is None else "no red block near the reported centre")
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    full = (camera.axes(CAM)[3] * L.SIZE / (CAM[0][2] - L.SIZE)) ** 2       # pixels of the top face
    area = stats[i, cv2.CC_STAT_AREA]
    if not .75 * full < area < 1.6 * full:
        reject(f"red blob area {area} px² outside {.75 * full:.0f}–{1.6 * full:.0f} px²")
        return None
    blob = max(cv2.findContours((labels == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=len)
    (u, w), _, _ = cv2.minAreaRect(blob)
    x, y = camera.unproject(CAM, (u, w), L.SIZE)[:2]
    if near is not None and not _within_tolerance("block centre", near, (x, y), reject):
        return None
    corners = np.array([camera.unproject(CAM, c, L.SIZE)[:2] for c in cv2.boxPoints(cv2.minAreaRect(blob))])
    edge = corners[1] - corners[0]
    return float(x), float(y), float((np.arctan2(edge[1], edge[0]) + np.pi / 4) % (np.pi / 2) - np.pi / 4)
