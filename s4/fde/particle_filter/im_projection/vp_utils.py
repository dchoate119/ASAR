# Daniel Choate
# Vanishing point of the taxiway lines (centerline + pavement edges) for camera pitch / yaw vs the road

import cv2
import numpy as np

from im_proj_utils import CAM_FORWARD_MP4


def read_frames(i0, n, path=CAM_FORWARD_MP4):
    """Read n consecutive frames starting at index i0, as RGB. Returns a list of (H, W, 3) arrays."""
    cap = cv2.VideoCapture(path)
    cap.set(cv2.CAP_PROP_POS_FRAMES, i0)
    frames = []
    for _ in range(n):
        ok, img = cap.read()
        if not ok:
            break
        frames.append(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    cap.release()
    return frames


def robust_line(pts, n_iter=3):
    """Fit x = a*y + b to (x, y) points, dropping outliers > 3 MAD each pass.

    Returns (a, b, inlier points (M, 2)), or None if fewer than 5 points remain.
    """
    p = np.asarray(pts, float)
    for _ in range(n_iter):
        if len(p) < 5:
            return None
        a, b = np.polyfit(p[:, 1], p[:, 0], 1)
        res = np.abs(p[:, 0] - (a * p[:, 1] + b))
        p = p[res < max(3 * np.median(res), 2.0)]
    if len(p) < 5:
        return None
    a, b = np.polyfit(p[:, 1], p[:, 0], 1)
    return a, b, p


def detect_lines(img, rows=(800, 1100), step=4, min_grass=15, margin=40):
    """Centerline and left/right pavement edges in an undistorted RGB frame, near-field rows only.

    Centerline: median x of yellow pixels in each row.
    Edges: first solid grass run (min_grass px) found outward from the centerline, starting margin px away.
    Returns dict 'c', 'l', 'r' -> (a, b, inlier pts) with x = a*y + b, or None if not found.
    """
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV).astype(int)
    H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    yellow = (H > 12) & (H < 40) & (S > 110) & (V > 140)
    grass = (H > 30) & (H < 90) & (S > 50)
    # solid grass: every pixel in a min_grass-wide window is grass (rejects specks)
    k = np.ones(min_grass)
    solid = np.array([np.convolve(g, k, mode="same") >= min_grass for g in grass[rows[0]:rows[1]]])

    ys = np.arange(rows[0], rows[1], step)
    c_pts = []
    for y in ys:
        xs = np.where(yellow[y])[0]
        if len(xs) > 2:
            c_pts.append((np.median(xs), y))
    c = robust_line(c_pts) if len(c_pts) else None
    if c is None:
        return {"c": None, "l": None, "r": None}

    l_pts, r_pts = [], []
    for y in ys:
        xc = int(c[0] * y + c[1])
        g = solid[y - rows[0]]
        left = np.where(g[:max(xc - margin, 0)])[0]
        right = np.where(g[xc + margin:])[0]
        if len(left):
            l_pts.append((left.max(), y))
        if len(right):
            r_pts.append((right.min() + xc + margin, y))
    return {"c": c,
            "l": robust_line(l_pts) if len(l_pts) else None,
            "r": robust_line(r_pts) if len(r_pts) else None}


def vanishing_points(lines):
    """Intersection (u, v) of each pair of detected lines: keys 'cl', 'cr', 'lr' (missing pairs skipped)."""
    vps = {}
    for k1, k2 in [("c", "l"), ("c", "r"), ("l", "r")]:
        f, g = lines[k1], lines[k2]
        if f is None or g is None or np.isclose(f[0], g[0]):
            continue
        v = (g[1] - f[1]) / (f[0] - g[0])
        vps[k1 + k2] = (f[0] * v + f[1], v)
    return vps


def vp_to_pitch_yaw(vp, K):
    """Camera pitch and yaw vs the road [deg] from a vanishing point (u, v).

    pitch = atan((cy - v) / fy), positive = nose down; yaw = atan((u - cx) / fx), positive = right.
    """
    u, v = vp
    return np.degrees(np.arctan((K[1, 2] - v) / K[1, 1])), np.degrees(np.arctan((u - K[0, 2]) / K[0, 0]))
