"""Finds the red block in the overhead picture. No AI: the block is the only red thing on the table."""
import cv2
import numpy as np

from so101 import camera

from . import layout as L

CAM = L.CAMERAS["overhead"]


def find_block(img):
    """(x, y, heading) of the block, or None if it is hidden or not lying flat on the table."""
    h, s, v = cv2.split(cv2.cvtColor(img, cv2.COLOR_BGR2HSV))
    red = (((h < 9) | (h > 170)) & (s > 120) & (v > 45)).astype(np.uint8)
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
    corners = np.array([camera.unproject(CAM, c, L.SIZE)[:2] for c in cv2.boxPoints(cv2.minAreaRect(blob))])
    edge = corners[1] - corners[0]
    return float(x), float(y), float((np.arctan2(edge[1], edge[0]) + np.pi / 4) % (np.pi / 2) - np.pi / 4)
