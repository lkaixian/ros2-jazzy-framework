"""Kinematic crowd simulation for RetraceTrail: the real PidExtension._retrace loop drives a point robot along a straight trail through walkers.

ROS-free: the lidar is ray casting against circles. Walkers step away when the robot is within 0.9 m (polite=True) or ignore it (polite=False, pessimistic). Used by test_retrace.py and
from the command line:  python3 src/pid_extension/test/crowd_sim.py [people] [runs]
"""
import math
import random
import sys
import time
from types import SimpleNamespace as N

from pid_extension.pid import PID
from pid_extension.pid_extension_node import PidExtension

PARAMS = dict(rate_hz=20.0, max_linear=0.3, turn_clearance=0.22, stop_distance=0.4, retrace_patience_sec=45.0, gap_clear_m=0.8)
ROBOT_R, PERSON_R = 0.18, 0.22
LENGTH = 7.0


def run(seed, people, patience=45.0, length=LENGTH, limit=240.0, polite=True):
    """-> dict(ok, msg, t, contacts, excuses). polite: a walker steps away at 0.5 m/s while the robot is within 0.9 m (people notice a robot); False = walkers ignore it."""
    rnd = random.Random(seed)
    P = dict(PARAMS, retrace_patience_sec=patience)
    walkers = [{'x': rnd.uniform(1.0, length - 0.5), 'y': rnd.uniform(-2.0, 2.0), 'wx': 0.0, 'wy': 0.0, 'v': rnd.uniform(0.3, 0.9)} for _ in range(people)]
    for w in walkers:
        w['wx'], w['wy'] = rnd.uniform(0.5, length), rnd.uniform(-2.0, 2.0)
    st = {'t': 0.0, 'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'v': 0.0, 'w': 0.0, 'excuse': 0, 'touch': set()}

    def ray(bearing):
        a = st['yaw'] + bearing
        dx, dy, best = math.cos(a), math.sin(a), math.inf
        for w in walkers:
            fx, fy = w['x'] - st['x'], w['y'] - st['y']
            t = fx * dx + fy * dy
            if t <= 0:
                continue
            d2 = fx * fx + fy * fy - t * t
            if d2 < PERSON_R ** 2:
                best = min(best, t - math.sqrt(PERSON_R ** 2 - d2))
        return best

    class Guard:
        def room(self, bearing, half=0.4):
            return min(ray(bearing + k * 0.1) for k in range(-int(half / 0.1), int(half / 0.1) + 1))

        def too_close(self, c):
            d = min((math.hypot(w['x'] - st['x'], w['y'] - st['y']) - PERSON_R for w in walkers), default=math.inf)
            return d if d < c else None

    class Ctl:
        cancelled = False

        def sleep(self, dt):
            st['t'] += dt
            st['x'] += st['v'] * math.cos(st['yaw']) * dt
            st['y'] += st['v'] * math.sin(st['yaw']) * dt
            st['yaw'] += st['w'] * dt
            for i, w in enumerate(walkers):
                d = math.hypot(w['wx'] - w['x'], w['wy'] - w['y'])
                if d < 0.3:
                    w['wx'], w['wy'] = rnd.uniform(0.5, length), rnd.uniform(-2.0, 2.0)
                elif polite and math.hypot(w['x'] - st['x'], w['y'] - st['y']) < 0.9:      # a person who sees the robot steps away from it
                    dd = max(1e-6, math.hypot(w['x'] - st['x'], w['y'] - st['y']))
                    w['x'] += 0.5 * dt * (w['x'] - st['x']) / dd
                    w['y'] += 0.5 * dt * (w['y'] - st['y']) / dd
                else:
                    w['x'] += w['v'] * dt * (w['wx'] - w['x']) / d
                    w['y'] += w['v'] * dt * (w['wy'] - w['y']) / d
                if st['v'] > 0.01 and math.hypot(w['x'] - st['x'], w['y'] - st['y']) < ROBOT_R + PERSON_R:
                    st['touch'].add(i)

    def cmd(v, w):
        st['v'], st['w'] = v, w

    me = N(last_trail=[(length - 0.2 * k, 0.0) for k in range(int(length / 0.2) + 1)], guard=Guard(), depth_guard=None,
           pids={'heading': PID(1.5, 0.0, 0.1, 0.6)}, get_parameter=lambda k: N(value=P[k]),
           _pose=lambda: (st['x'], st['y'], st['yaw']), _cmd=cmd, _stop=lambda: cmd(0.0, 0.0),
           _excuse=lambda now: st.__setitem__('excuse', st['excuse'] + 1))
    me._room = lambda b: PidExtension._room(me, b)
    real = time.monotonic
    time.monotonic = lambda: st['t']
    try:
        ok, msg = PidExtension._retrace(me, {'speed': '0.2', 'timeout_ms': str(int(limit * 1000))}, Ctl())
    finally:
        time.monotonic = real
    return {'ok': ok, 'msg': msg, 't': st['t'], 'contacts': len(st['touch']), 'excuses': st['excuse']}


def main():
    people, runs = (int(a) for a in (sys.argv[1:3] + ['6', '30'][len(sys.argv[1:3]):])[:2])
    res = [run(s, people, polite='ignore' not in sys.argv) for s in range(runs)]
    ok = [r for r in res if r['ok']]
    print(f'{people} people, {runs} runs: arrived {len(ok)}/{runs}, contacts in {sum(1 for r in res if r["contacts"])} runs, '
          f'median time {sorted(r["t"] for r in ok)[len(ok) // 2] if ok else float("nan"):.0f} s (straight line = {LENGTH / 0.2:.0f} s), '
          f'excuse-mes per run {sum(r["excuses"] for r in res) / runs:.1f}')
    for r in res:
        if not r['ok']:
            print('  failed:', r['msg'])


if __name__ == '__main__':
    main()
