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


def confirm_scene(img, decision):
    """Refine the selected cube and check the fixed landmarks against the camera calibration."""
    if None in (decision.block, decision.wall, decision.goal):
        return None
    wall = table_point(decision.wall, L.WALL_HEIGHT)
    goal = table_point(decision.goal, 0)
    if (np.linalg.norm(wall - L.WALL) > L.VISION_TOLERANCE or
            np.linalg.norm(goal - L.GOAL) > L.VISION_TOLERANCE):
        return None
    return find_block(img, table_point(decision.block, L.SIZE))


def find_block(img, near=None):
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
        return None
    i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    full = (camera.axes(CAM)[3] * L.SIZE / (CAM[0][2] - L.SIZE)) ** 2       # pixels of the top face
    if not .75 * full < stats[i, cv2.CC_STAT_AREA] < 1.6 * full:
        return None
    blob = max(cv2.findContours((labels == i).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], key=len)
    (u, w), _, _ = cv2.minAreaRect(blob)
    x, y = camera.unproject(CAM, (u, w), L.SIZE)[:2]
    if near is not None and np.linalg.norm(near - (x, y)) > L.VISION_TOLERANCE:
        return None
    corners = np.array([camera.unproject(CAM, c, L.SIZE)[:2] for c in cv2.boxPoints(cv2.minAreaRect(blob))])
    edge = corners[1] - corners[0]
    return float(x), float(y), float((np.arctan2(edge[1], edge[0]) + np.pi / 4) % (np.pi / 2) - np.pi / 4)
