import math

import numpy as np

from bt_common import terrain

FX = FY = 380.0
CX, CY, W, H = 320.0, 240.0, 640, 480


def floor(pitch_deg=20.0, h=0.8, bump=None, hole=None):
    """Depth image (m) of a flat floor seen from a camera h m up pitched down pitch_deg; bump = (z0, z1, height_m), hole = (z0, z1, depth_m)."""
    th = math.radians(pitch_deg)
    n = np.array([0.0, math.cos(th), math.sin(th)])
    v, u = np.mgrid[0:H, 0:W]
    d = np.stack([(u - CX) / FX, (v - CY) / FY, np.ones((H, W))], -1)
    nd = d @ n
    z = np.where(nd > 0.05, h / np.maximum(nd, 0.05), 0.0)
    for spec, sign in ((bump, -1), (hole, 1)):
        if spec:
            z0, z1, m = spec
            # the surface within z0..z1 shifted by m along the normal: a plane at height h - sign*... (bump above the floor, hole below)
            zz = (h + sign * m) / np.maximum(nd, 0.05)
            z = np.where((z >= z0) & (z < z1), zz, z)
    return z


def check(depth, base=None):
    pts = terrain.strip_points(depth, FX, FY, CX, CY)
    return pts, terrain.classify(pts, base) if base else None


def baseline(**kw):
    pts, _ = check(floor(**kw))
    return terrain.fit_plane(pts)


def test_baseline_recovers_the_camera_height_and_flat_floor_is_flat():
    b = baseline()
    assert abs(terrain.height(b) - 0.8) < 0.02
    assert check(floor(), b)[1][0] == 'flat'


def test_a_hole_and_a_low_step_ahead_are_found_with_their_distance():
    b = baseline()
    state, _, dist = check(floor(hole=(1.0, 1.4, 0.08)), b)[1]
    assert state == 'hole' and 0.95 < dist < 1.2
    state, _, dist = check(floor(bump=(0.9, 1.3, 0.06)), b)[1]
    assert state == 'step' and 0.8 < dist < 1.1


def test_an_incline_is_a_slope_and_small_dips_are_ignored():
    b = baseline()
    assert check(floor(pitch_deg=28.0), b)[1][0] == 'slope'      # the same floor seen 8 degrees steeper
    assert check(floor(hole=(1.0, 1.4, 0.02)), b)[1][0] in ('flat', 'slope')      # a 2 cm dip is carpet, not a hole


def test_no_depth_is_unknown_not_a_hole():
    b = baseline()
    assert check(np.zeros((H, W)), b)[1][0] == 'unknown'


def test_the_mux_caps_an_incline_and_stops_forward_motion_at_a_step_but_never_reverse():
    from bt_common.cmd_vel_mux import terrain_limit
    assert terrain_limit(0.3, {}) == 0.3                                             # no fresh check: unchanged
    assert terrain_limit(0.3, {'state': 'flat'}) == 0.3
    assert terrain_limit(0.3, {'state': 'slope'}) == 0.15 and terrain_limit(0.1, {'state': 'slope'}) == 0.1
    assert terrain_limit(0.2, {'state': 'hole', 'dist_m': 0.8}) == 0.0
    assert terrain_limit(0.2, {'state': 'step', 'dist_m': 1.4}) == 0.2               # too far to matter yet
    assert terrain_limit(-0.1, {'state': 'hole', 'dist_m': 0.6}) == -0.1             # backing away is always allowed
