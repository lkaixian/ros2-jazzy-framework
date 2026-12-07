import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(__file__))
from lidar_offset import icp, lidar_in_base, rot, scan_points  # noqa: E402

# a 5 x 4 m room with a box and a pillar (shape to match on), lidar 0 deg points to the REAR of the base (yaw pi), like the real mount
WALLS = [((0, 0), (5, 0)), ((5, 0), (5, 4)), ((5, 4), (0, 4)), ((0, 4), (0, 0)),
         ((2, 1), (3, 1)), ((3, 1), (3, 2)), ((3, 2), (2, 2)), ((2, 2), (2, 1)), ((4, 3), (4.4, 3)), ((4.4, 3), (4.4, 3.4))]


def scan(pose, lidar_base, lidar_yaw, noise=0.005, seed=0):
    """Ranges (720 beams) seen from a lidar mounted at lidar_base on a robot at pose (x, y, yaw)."""
    x, y, th = pose
    o = np.array([x, y]) + rot(th) @ np.array(lidar_base)
    a0 = th + lidar_yaw
    ang = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    out = np.full(720, np.inf)
    for i, a in enumerate(ang):
        d = np.array([math.cos(a0 + a), math.sin(a0 + a)])
        for p, q in WALLS:
            p, q = np.array(p, float), np.array(q, float)
            m = np.array([d, p - q]).T
            if abs(np.linalg.det(m)) < 1e-9:
                continue
            r, s = np.linalg.solve(m, p - o)
            if r > 0 and 0 <= s <= 1:
                out[i] = min(out[i], r)
    return out + np.random.default_rng(seed).normal(0, noise, 720), -math.pi, 2 * math.pi / 720


@pytest.mark.parametrize('turn_deg', [70, -80])
def test_a_turn_in_place_recovers_where_the_lidar_is(turn_deg):
    truth, yaw = (0.17, -0.03), math.pi
    p0, p1 = (1.0, 0.8, 0.3), (1.0, 0.8, 0.3 + math.radians(turn_deg))        # the robot turns about its own centre
    a = scan_points(*scan(p0, truth, yaw, seed=1))
    b = scan_points(*scan(p1, truth, yaw, seed=2))
    R, t, rms = icp(a, b, math.radians(turn_deg * 0.95))                       # odometry 5 % short: ICP must still find the real angle
    (x, y), phi, _ = lidar_in_base(R, t, yaw)
    assert abs(math.degrees(phi) - turn_deg) < 0.5
    assert abs(x - truth[0]) < 0.01 and abs(y - truth[1]) < 0.01, (x, y)
    assert rms < 0.02


def test_a_small_turn_is_refused():
    a = scan_points(*scan((1, 0.8, 0.3), (0.15, 0), math.pi))
    with pytest.raises(ValueError):
        lidar_in_base(*icp(a, a, 0.0)[:2], math.pi)
