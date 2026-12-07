"""Floor check from a depth image: is the ground ahead flat, a slope, a low step / bump, or a hole? ROS-free (numpy).

The first frames (robot on flat floor, learned at start-up) give the baseline floor plane in the camera frame: y = a x + b z + c (camera y points
down, z forward). Later frames are compared with it on the strip the robot will drive over (0.5-1.6 m ahead, +-0.35 m wide): points more than
`step_m` ABOVE the plane are a step / bump / cable, more than `hole_m` BELOW it a hole or drop, and a refitted plane tilted more than `slope_deg`
away from the baseline is an incline (or the robot pitching). shortcut: depth only (no IMU: a D435 has none, the Kobuki gyro is yaw-only), one
camera, no memory between frames, black or shiny floor returns no depth and reads as 'unknown', never as a hole. Thresholds are first guesses to be
measured on the real floor, a threshold and a board ramp.
"""
import math

import numpy as np

AHEAD = (0.5, 1.6)      # m of depth the strip covers
HALF_WIDTH = 0.35       # m either side of the robot's line


def strip_points(depth_m, fx, fy, cx, cy, step=6):
    """Valid 3D points (camera frame, metres) of the lower half of the image on the straight-ahead strip: (N, 3) array of x, y, z."""
    h, w = depth_m.shape
    vs, us = np.arange(h // 2, h, step), np.arange(0, w, step)
    z = depth_m[np.ix_(vs, us)]
    u, v = np.meshgrid(us, vs)
    x, y = (u - cx) * z / fx, (v - cy) * z / fy
    ok = (z > AHEAD[0]) & (z < AHEAD[1]) & (np.abs(x) < HALF_WIDTH)
    return np.stack([x[ok], y[ok], z[ok]], axis=1)


def fit_plane(pts, trim=0.02, tries=60, prefer=None):
    """y = a x + b z + c: the plane most points lie within `trim` m of (RANSAC, fixed seed), refitted by least squares on those points, so a box or a
    hole covering a third of the strip does not tilt it. prefer = a known floor plane: of the planes with nearly the most inliers, the one closest to it wins
    (a hole is a second, parallel plane: without this the step between them could be mistaken for a slope). -> (a, b, c) or None with fewer than 30 points or no plane most points agree on."""
    if len(pts) < 30:
        return None
    A = np.c_[pts[:, 0], pts[:, 2], np.ones(len(pts))]
    rng = np.random.default_rng(0)
    cands = []
    for _ in range(tries):
        i = rng.choice(len(pts), 3, replace=False)
        try:
            coef = np.linalg.solve(A[i], pts[i, 1])
        except np.linalg.LinAlgError:
            continue
        cands.append((np.abs(A @ coef - pts[:, 1]) < trim, coef))
    if not cands:
        return None
    top = max(c[0].sum() for c in cands)
    ok = [c for c in cands if c[0].sum() >= 0.85 * top]
    best = max(ok, key=lambda c: c[0].sum())[0] if prefer is None else min(ok, key=lambda c: tilt_deg((c[1][0], c[1][1], c[1][2]), prefer))[0]
    if best.sum() < max(30, 0.4 * len(pts)):
        return None
    coef, *_ = np.linalg.lstsq(A[best], pts[best, 1], rcond=None)
    return tuple(float(c) for c in coef)


def height(plane):
    """Camera height above that floor plane (m)."""
    a, b, c = plane
    return c / math.sqrt(1 + a * a + b * b)


def tilt_deg(p, q):
    """Angle between two floor planes' normals (degrees)."""
    n1, n2 = np.array([p[0], -1.0, p[1]]), np.array([q[0], -1.0, q[1]])
    return math.degrees(math.acos(max(-1.0, min(1.0, float(n1 @ n2 / (np.linalg.norm(n1) * np.linalg.norm(n2)))))))


def classify(pts, base, step_m=0.04, hole_m=0.06, slope_deg=4.0, min_frac=0.03):
    """-> (state, slope_deg, dist_m): 'flat' | 'slope' | 'step' | 'hole' | 'unknown' (too little depth on the strip), and the distance of the
    nearest flagged point (None for flat / slope / unknown)."""
    if len(pts) < 30:
        return 'unknown', 0.0, None
    cur = fit_plane(pts, prefer=base)      # first: is the whole strip one plane tilted away from the baseline? then it is an incline, not a step
    tilt = 0.0 if cur is None else tilt_deg(cur, base)
    if tilt > slope_deg:
        return 'slope', tilt, None
    a, b, c = base
    r = pts[:, 1] - (a * pts[:, 0] + b * pts[:, 2] + c)      # + = below the baseline floor (y points down), - = above it
    n = max(10, int(min_frac * len(pts)))
    for state, bad in (('hole', r > hole_m), ('step', r < -step_m)):
        if bad.sum() >= n:
            return state, tilt, float(pts[bad, 2].min())
    return 'flat', tilt, None
