"""Hang a bag on the arm by its handle: where the gripper goes, and how two cameras' readings of the handle are merged. Pure maths, no ROS.

Sequence at the handle point P (arm base frame, the middle of the loop): `pre` (stand off toward the base, level) -> `through` (past the loop)
-> `up` (lifted so the loop's top rests on the gripper) -> `up_tilted` (joint 4 turned so the fingers point a little up: the loop slides back
toward the wrist and cannot slip off the tips) -> `back` (pulled back toward the base with that tilt). Whether the arm may drive each leg is
motion.plan_route's decision (free-space map), taken by the caller before anything moves.
IDEAL CASE: loop plane facing the robot, a handle that hangs free; the hand-eye numbers are unverified (param/arm_hand_eye.yaml).
"""
import math

import numpy as np

from arm_control.ik import EE, solve
from arm_control.free_map import JOINTS
from arm_control.motion import Refused


def fuse(points, tol=0.03):
    """points = {camera name: xyz or None} -> (xyz, text). Needs EVERY camera to see the handle and agree within `tol` m (distance between them);
    the result is their mean. Raises Refused otherwise: one camera alone could be a wrong depth reading."""
    seen = {k: np.asarray(v, float) for k, v in points.items() if v is not None}
    if len(seen) < len(points):
        raise Refused('handle not measured by ' + ', '.join(sorted(set(points) - set(seen))))
    pts = list(seen.values())
    gap = max(float(np.linalg.norm(a - b)) for a in pts for b in pts)
    if gap > tol:
        raise Refused(f'the cameras disagree by {gap * 100:.1f} cm (limit {tol * 100:.0f} cm): ' + '; '.join(f'{k} {np.round(v, 3).tolist()}' for k, v in seen.items()))
    return np.mean(pts, axis=0), f'agree within {gap * 100:.1f} cm'


def waypoints(p, pre=0.08, through=0.05, lift=0.04):
    """{'pre', 'through', 'up', 'back'} xyz for a handle middle p: horizontal direction h from the base to p; `back` = pre height + lift."""
    p = np.asarray(p, float)
    r = math.hypot(p[0], p[1])
    if r < 0.05:
        raise Refused(f'handle {np.round(p, 3).tolist()} is above the arm base')
    h, z = np.array([p[0] / r, p[1] / r, 0.0]), np.array([0.0, 0.0, lift])
    thr = p + h * through
    return {'pre': p - h * pre, 'through': thr, 'up': thr + z, 'back': p - h * pre + z}


def pitch_of(arm, q):
    x = arm.pose(EE, q)[:3, 0]
    return math.atan2(x[2], math.hypot(x[0], x[1]))


def tilt_up(arm, q, limits, delta):
    """q with joint 4 turned by `delta` rad toward fingers-up (the sign is found with the forward kinematics, not assumed), kept inside the taught limits.
    Raises Refused when joint 4 cannot go that way."""
    base, best = pitch_of(arm, q), None
    for sign in (1.0, -1.0):
        lo, hi = limits['joint4']
        q4 = min(hi, max(lo, q['joint4'] + sign * delta))
        cand = dict(q, joint4=q4)
        gain = pitch_of(arm, cand) - base
        if best is None or gain > best[0]:
            best = (gain, cand)
    if best[0] < 0.5 * delta:
        raise Refused(f'joint 4 cannot tilt the fingers up by {math.degrees(delta):.0f} deg inside its taught range (only {math.degrees(best[0]):.0f} deg)')
    return best[1]


def plan_hang(arm, cur, p, limits, ws_min, ws_max, pitch=math.radians(10), tilt=math.radians(15), pre=0.08, through=0.05, lift=0.04):
    """Ordered [(name, joint dict)] for the hang: pre, through, up, up_tilted, back. Raises Refused for a point outside the workspace or an unreachable pose."""
    way = waypoints(p, pre, through, lift)
    for name, xyz in way.items():
        if not all(lo <= v <= hi for v, lo, hi in zip(xyz, ws_min, ws_max)):
            raise Refused(f'{name} point {np.round(xyz, 3).tolist()} is outside the workspace {list(ws_min)}..{list(ws_max)}')
    seeds = [tuple(cur[j] for j in JOINTS)]
    out = []
    for name in ('pre', 'through', 'up'):
        q = solve(arm, way[name], pitch, seeds=seeds, limits=limits)
        if q is None:
            raise Refused(f'no arm pose inside the taught joint range reaches the {name} point {np.round(way[name], 3).tolist()} at finger pitch {math.degrees(pitch):.0f} deg')
        out.append((name, q))
        seeds = [tuple(q[j] for j in JOINTS)]
    tilted = tilt_up(arm, out[-1][1], limits, tilt)
    out.append(('up_tilted', tilted))
    want = pitch_of(arm, tilted)
    back = solve(arm, way['back'], want, seeds=[tuple(tilted[j] for j in JOINTS)], limits=limits)
    if back is None:
        raise Refused(f'no arm pose inside the taught joint range reaches the back point {np.round(way["back"], 3).tolist()} with the fingers tilted up')
    out.append(('back', back))
    return out
