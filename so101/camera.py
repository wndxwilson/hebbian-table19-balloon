"""Where things are in a picture. A camera is (position, look-at point, image up, vertical field of view in degrees,
width, height)."""
import numpy as np


def axes(camera):
    """Right, up and back unit vectors of a camera, and its focal length in pixels."""
    pos, target, up, fovy, _, h = camera
    back = np.subtract(pos, target).astype(float)
    back /= np.linalg.norm(back)
    right = np.cross(up, back)
    right /= np.linalg.norm(right)
    return right, np.cross(back, right), back, h / 2 / np.tan(np.radians(fovy / 2))


def project(camera, p):
    """World point to pixel."""
    pos, _, _, _, w, h = camera
    r, u, b, f = axes(camera)
    d = np.subtract(p, pos)
    return np.array([w / 2 + f * (d @ r) / -(d @ b), h / 2 - f * (d @ u) / -(d @ b)])


def unproject(camera, px, z):
    """Pixel to the world point at height z."""
    pos, _, _, _, w, h = camera
    r, u, b, f = axes(camera)
    ray = (px[0] - w / 2) / f * r - (px[1] - h / 2) / f * u - b
    return np.array(pos) + ray * (z - pos[2]) / ray[2]
