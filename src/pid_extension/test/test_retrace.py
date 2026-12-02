import math
from types import SimpleNamespace as NS

from pid_extension.excuse import other_person_near, should_excuse
from pid_extension.retrace import forward_speed, retrace_step
from pid_extension.trail import Trail


def test_empty_trail():
    assert retrace_step((0, 0, 0), [], 0) == (0, None, 0.0, False)


def test_facing_the_wrong_way_turns_in_place():
    path = [(0.0, 0.0), (-1.0, 0.0), (-2.0, 0.0)]       # newest first, robot at the newest crumb facing +x, path leads to -x
    idx, tgt, err, done = retrace_step((0.0, 0.0, 0.0), path, 0)
    assert tgt == (-1.0, 0.0) and not done and abs(abs(err) - math.pi) < 1e-6
    assert forward_speed(err, 0.2) == 0.0
    assert forward_speed(0.0, 0.2) == 0.2 and 0 < forward_speed(0.4, 0.2) < 0.2


def test_bending_path_steers_to_the_bend_then_on():
    path = [(0.0, 0.0), (-0.5, 0.0), (-1.0, 0.0), (-1.0, -0.5), (-1.0, -1.0), (-1.0, -1.5)]
    idx, tgt, err, _ = retrace_step((-0.4, 0.0, math.pi), path, 0)          # facing -x, driving back
    assert tgt == (-1.0, 0.0) and abs(err) < 1e-6
    idx, tgt, err, _ = retrace_step((-1.0, -0.1, math.pi), path, idx)       # at the bend: next crumb is to the left of a robot facing -x
    assert tgt in ((-1.0, -0.5), (-1.0, -1.0))
    assert err > 0.5                                                         # south of a robot facing west = left


def test_progress_never_goes_back_and_arrival():
    path = [(float(-i) * 0.25, 0.0) for i in range(9)]
    idx = 0
    for x in (-0.5, -1.0, -1.5):
        idx, _, _, _ = retrace_step((x, 0.0, math.pi), path, idx)
    assert idx >= 6
    assert retrace_step((0.0, 0.0, math.pi), path, idx)[0] == idx
    assert retrace_step((-1.8, 0.0, math.pi), path, idx)[3] is True
    assert retrace_step((-1.5, 0.0, math.pi), path, idx)[3] is False


def test_trail_history_survives_target_pruning():
    t = Trail()
    for i in range(10):
        t.add((i * 0.3, 0.0))
    t.target((2.0, 0.0))
    assert len(t.crumbs) < 10 and len(t.history) == 10


def test_excuse_decision():
    assert should_excuse(1.5, True, None)
    assert not should_excuse(0.5, True, None)          # not blocked long enough
    assert not should_excuse(None, True, None)         # not blocked
    assert not should_excuse(2.0, False, None)         # nobody to ask
    assert not should_excuse(2.0, True, 5.0)           # asked 5 s ago
    assert should_excuse(2.0, True, 12.0)


def test_other_person_near():
    ps = [NS(track_id=1, distance_m=1.0), NS(track_id=2, distance_m=3.0), NS(track_id=3, distance_m=0.0)]
    assert not other_person_near(ps, 1)                # only the followed one is close (2 too far, 3 unranged)
    assert other_person_near(ps, 2)


def test_blocked_retrace_says_excuse_me_sidesteps_then_carries_on():
    import math
    from types import SimpleNamespace as N
    from pid_extension.pid import PID
    from pid_extension.pid_extension_node import PidExtension
    P = dict(rate_hz=20.0, max_linear=0.3, avoid_turn=0.5, turn_clearance=0.3, slow_ramp=0.3, detour_after_sec=1.0, max_detours=3, blocked_give_up_sec=3.0)
    st = {'t': 0.0, 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'cmds': [], 'excuse': 0}

    class Guard:
        def blocked(self, v):      # a box at (1.0, 0): in the way when closer than 0.45 m and within 35 degrees of the heading
            dx, dy = 1.0 - st['x'], -st['y']
            d = math.hypot(dx, dy)
            return d if v > 0.0 and d < 0.45 and abs(math.atan2(math.sin(math.atan2(dy, dx) - st['yaw']), math.cos(math.atan2(dy, dx) - st['yaw']))) < 0.6 else None
        def too_close(self, c): return None
        def slow_factor(self, v, ramp=0.3): return 1.0
        def freer_side(self): return 1

    class Ctl:
        cancelled = False
        def sleep(self, dt):
            st['t'] += dt
            v, w = st['cmds'][-1]
            st['x'] += v * math.cos(st['yaw']) * dt
            st['y'] += v * math.sin(st['yaw']) * dt
            st['yaw'] += w * dt

    me = N(last_trail=[(2.0, 0.0), (1.5, 0.0), (1.0, 0.0), (0.5, 0.0), (0.0, 0.0)], guard=Guard(), depth_guard=None,
           pids={'heading': PID(1.5, 0.0, 0.1, 0.6)}, get_parameter=lambda k: N(value=P[k]),
           _pose=lambda: (st['x'], st['y'], st['yaw']), _cmd=lambda v, w: st['cmds'].append((v, w)), _stop=lambda: None,
           _excuse=lambda now: st.__setitem__('excuse', st['excuse'] + 1), get_logger=lambda: N(info=lambda m: None))
    me._near = lambda v: PidExtension._near(me, v)
    me._side = lambda: PidExtension._side(me)
    import time
    real = time.monotonic
    time.monotonic = lambda: st['t']
    try:
        ok, msg = PidExtension._retrace(me, {'speed': '0.2'}, Ctl())
    finally:
        time.monotonic = real
    assert st['excuse'] >= 1 and ok is True, (ok, msg, st)
