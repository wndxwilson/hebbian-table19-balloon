"""Measure the physical scene from the USB crop. The fixed wall anchors the arm coordinate system."""
import base64
from itertools import product
from types import SimpleNamespace

import cv2
import numpy as np

from . import layout as L


def blobs(mask, minimum):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c in contours if cv2.contourArea(c) >= minimum]


def centre(contour):
    m = cv2.moments(contour)
    return np.array([m["m10"], m["m01"]]) / m["m00"]


def project(P, points):
    xyz = np.atleast_2d(points)
    uv = xyz @ P[:, :3].T + P[:, 3]
    if np.any(uv[:, 2] <= 0):
        raise ValueError("Object behind the camera.")
    return uv[:, :2] / uv[:, 2:]


def wall_candidates(mask):
    """Intersect the straight sides instead of treating a rounded corner as several edges."""
    for c in blobs(mask, 600):
        x, y, w, h = cv2.boundingRect(c)
        if min(x, y, mask.shape[1]-x-w, mask.shape[0]-y-h) < 2:
            continue
        hull = cv2.convexHull(c)
        area = cv2.contourArea(hull)
        if len(hull) < 6 or cv2.contourArea(c) < .87 * area:
            continue
        points = cv2.approxPolyN(np.float32(hull), 6).reshape(-1, 2)
        if len(points) != 6 or cv2.contourArea(points) > 1.06 * area:
            continue
        sides = np.roll(points, -1, axis=0) - points
        lengths = np.linalg.norm(sides, axis=1)
        if lengths.min() < 7 or np.max(lengths / np.roll(lengths, 3)) > 1.5:
            continue
        # Opposite edges of each face must point in roughly opposite directions.
        unit = sides / lengths[:, None]
        if np.all((unit[:3] * unit[3:]).sum(axis=1) < -.94):
            yield np.float64(points)


def wall_outline(hsv):
    """Find a repeatable silhouette as the dark faces blend into the shadow."""
    samples = []
    for value in range(44, 86, 2):
        candidates = list(wall_candidates(cv2.inRange(hsv, (0, 0, 0), (179, 255, value))))
        if len(candidates) == 1:
            samples.append(candidates[0])
    if len(samples) < 3:
        raise ValueError("Overhead image · could not measure six distinct power bank edges.")
    # Choose the best-supported outline instead of aligning to the first threshold.
    points = np.stack(samples)
    rolls = np.stack([np.roll(points, shift, axis=1) for shift in range(6)])
    distances = np.linalg.norm(rolls[:, None] - points[None, :, None], axis=-1).max(axis=-1)
    support = distances.min(axis=0) <= 4
    winner = int(support.sum(axis=1).argmax())
    keep = np.flatnonzero(support[winner])
    if len(keep) < max(3, len(points)//2 + 1):
        raise ValueError("Overhead image · the power bank outline is inconsistent across brightness levels.")
    shifts = distances[:, winner].argmin(axis=0)
    return np.median(rolls[shifts[keep], keep], axis=0)


def wall_models():
    # Six silhouette corners of a box viewed from each above-table quadrant.
    centre3 = np.array([*L.WALL, L.WALL_HEIGHT/2]) * 1000
    half = np.array([L.WALL_LENGTH, L.WALL_THICK, L.WALL_HEIGHT]) * 500
    offsets = np.array(list(product([-1, 1], repeat=3))) * half
    for sx, sy in product([-1, 1], repeat=2):
        right = np.array([-sy, sx, 0])
        down = np.cross(right, [sx, sy, 1])
        view = np.float32(offsets @ np.array([right, down]).T)
        order = cv2.convexHull(view, returnPoints=False).ravel()
        yield np.ascontiguousarray(offsets[order] + centre3), offsets + centre3


def projection(hsv, crop, yellow, green):
    """Anchor each camera pose to the fixed wall, then check scale against the cube."""
    cube_px, goal_px = centre(yellow), centre(green)
    outline = wall_outline(hsv)
    fits = []
    for model, corners in wall_models():
        for shift in range(6):
            pixels = np.roll(outline, shift, axis=0)
            for f in np.geomspace(350, 2200, 15):
                K = np.array([[f, 0, 640-crop[0]], [0, f, 360-crop[1]], [0, 0, 1.]])
                try:
                    valid, r, t = cv2.solvePnP(model, pixels, K, None, flags=cv2.SOLVEPNP_SQPNP)
                    if not valid:
                        continue
                    r, t = cv2.solvePnPRefineLM(model, pixels, K, None, r, t)
                except cv2.error:
                    continue
                R = cv2.Rodrigues(r)[0]
                eye = (-R.T @ t).ravel()
                if not (220 < eye[2] < 1600 and R[2, 2] < -.25):
                    continue
                P = K @ np.column_stack((R, t))
                if np.min(corners @ P[2, :3] + P[2, 3]) <= 0:
                    continue
                delta = np.linalg.norm(project(P, model) - pixels, axis=1)
                if not delta.max() < 3:
                    continue
                # A pose that explains only the chosen six corners can put the other
                # two outside the observed silhouette. Check the entire box.
                contour = np.float32(outline)
                if any(cv2.pointPolygonTest(contour, tuple(pt.tolist()), True) < -3
                       for pt in project(P, corners)):
                    continue
                cube = on_plane(P, cube_px, L.SIZE*500)[0]
                goal = on_plane(P, goal_px)[0]
                if not (cube[1] > L.WALL_Y*1000 + 20 and goal[1] < L.WALL_Y*1000 - 20):
                    continue
                if not all(85 < pt[0] < 300 and abs(pt[1]) < 150 for pt in (cube, goal)):
                    continue
                fits.append((np.sqrt(np.mean(delta**2)), P))
    if not fits:
        raise ValueError("Cannot match the wall geometry. Check wall size and the left-to-right setup.")
    best_wall = min(error for error, _ in fits)
    if best_wall > 1.8:
        raise ValueError("Wall fit is uncertain. Check the overhead view.")
    matches = []
    for error, P in fits:
        if error > min(1.8, best_wall + .30):
            continue
        fit = fit_cube(P, yellow)
        if fit is None:
            continue
        cube, yaw, edge_error = fit
        goal = cv2.minAreaRect(np.float32(on_plane(P, green)))[0]
        matches.append((error + edge_error, P, np.array([cube, goal]), yaw))
    if not matches:
        raise ValueError(f"Yellow shape does not match a {L.SIZE * 1000:g} mm cube at the wall scale.")
    _, P, targets, yaw = min(matches, key=lambda fit: fit[0])
    # A better silhouette alone cannot settle materially different arm targets.
    if any(np.max(np.linalg.norm(other-targets, axis=1)) > 5 for _, _, other, _ in matches):
        raise ValueError("Uncertain object distances. Keep the overhead camera fixed with the wall fully visible.")
    return P, outline, targets[0], yaw


def on_plane(P, pixels, z=0):
    H = P[:, [0, 1, 3]].copy()
    H[:, 2] += P[:, 2] * z
    return cv2.perspectiveTransform(np.float64(pixels).reshape(1, -1, 2), np.linalg.inv(H))[0]


def fit_cube(P, contour):
    """Match the full 3D cube silhouette, including the perspective shift of the top."""
    size = L.SIZE * 1000
    xy = on_plane(P, centre(contour), size/2)[0]
    if not (80 < xy[0] < 300 and abs(xy[1]) < 150):
        return None
    hull = cv2.convexHull(contour).astype(np.float32)
    area = cv2.contourArea(hull)
    if cv2.contourArea(contour) <= .70 * area:
        return None
    corners = np.array(list(product([-.5, .5], [-.5, .5], [0, 1]))) * size
    best = None
    for angle in np.radians(np.arange(-45, 45, 3)):
        a, b = np.cos(angle), np.sin(angle)
        pts = corners.copy()
        pts[:, :2] = pts[:, :2] @ [[a, b], [-b, a]]
        pos = xy.copy()
        for step in range(2):
            outline = cv2.convexHull(np.float32(project(P, pts + [*pos, 0])))
            if step == 0:
                pos += xy - on_plane(P, centre(outline), size/2)[0]
        intersection = cv2.intersectConvexConvex(hull, outline)[0]
        union = area + cv2.contourArea(outline) - intersection
        if intersection / union <= .70:
            continue
        # Mismatched area divided by perimeter approximates boundary error in pixels.
        error = (union - intersection) / cv2.arcLength(hull, True)
        if best is None or error < best[2]:
            best = pos, angle, error
    return best


def decode(url, crop):
    image = cv2.imdecode(np.frombuffer(base64.b64decode(url.split(",", 1)[1]), np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape[:2] != (crop[3], crop[2]):
        raise ValueError("Unexpected USB image size.")
    return image, cv2.cvtColor(image, cv2.COLOR_BGR2HSV)


def cube_mask(hsv):
    """Require a saturated yellow face, retaining the darker sides for the box fit."""
    labels_count, labels = cv2.connectedComponents(cv2.inRange(hsv, (17, 85, 90), (37, 255, 255)))
    core = cv2.inRange(hsv, (17, 110, 95), (37, 255, 255))
    counts = np.bincount(labels[core > 0], minlength=labels_count)
    keep = counts >= 80
    keep[0] = False
    return np.uint8(keep[labels]) * 255


def locate(url, crop, previous=None):
    image, hsv = decode(url, crop)
    yellow_mask = cube_mask(hsv)
    cubes = blobs(yellow_mask, 80)
    if len(cubes) != 1:
        raise ValueError("Need one clearly visible yellow cube.")
    # A dark reflection on the power bank can have the same hue as the green print.
    green = blobs(cv2.inRange(hsv, (39, 50, 90), (93, 255, 255)), 45)
    if not green:
        raise ValueError("Green marker missing.")
    hull = cv2.convexHull(np.vstack(green))
    if previous is None:
        P, black, cube, yaw = projection(hsv, crop, cubes[0], hull)
    else:
        P, black = previous.P, wall_outline(hsv)
        shift = min(np.max(np.linalg.norm(np.roll(black, n, axis=0)-previous.black, axis=1)) for n in range(6))
        if shift > 3:
            raise ValueError("The wall or camera moved. Plan again.")
        fit = fit_cube(P, cubes[0])
        if fit is None:
            raise ValueError("Cannot match the yellow cube. Check lighting and occlusion.")
        cube, yaw, _ = fit
    wall = np.array(L.WALL)*1000
    half = np.array([L.WALL_LENGTH, L.WALL_THICK])*500 + 6
    rect = cv2.minAreaRect(np.float32(on_plane(P, hull)))
    if not (25 < min(rect[1]) and max(rect[1]) < 110):
        raise ValueError("Green marker is ambiguous.")
    goal = np.array(rect[0])
    for point in (cube, goal, wall):
        if not (100 < point[0] < 277 and abs(point[1]) < 123):
            raise ValueError("Object outside the working area.")
    for point in (cube, goal):
        if np.all(abs(point - wall) < half + L.SIZE * 710):
            raise ValueError("Too close to the wall.")
    return SimpleNamespace(cube=cube/1000, yaw=yaw, goal=goal/1000, wall=wall/1000, black=black,
                           half=(*half/1000, L.WALL_HEIGHT/2 + .005), P=P)


def unchanged(before, after):
    for name in ("cube", "goal", "wall"):
        if not np.linalg.norm(getattr(before, name) - getattr(after, name)) < .004:
            raise ValueError(f"{name} moved. Plan again.")
    if abs(np.sin(2*(before.yaw-after.yaw))) > .25:
        raise ValueError("Object orientation changed. Plan again.")
