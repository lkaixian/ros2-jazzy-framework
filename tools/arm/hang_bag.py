#!/usr/bin/env python3
"""Hang a bag on the arm through its handle, seeing it with BOTH cameras at once: the OAK on the gripper (eye-in-hand) and the RealSense on the base.
   python3 tools/arm/hang_bag.py            plan only: nothing is ever sent to the arm
   python3 tools/arm/hang_bag.py --live     E may drive the arm (hand on the 12 V supply, hang the bag on a hook first)
Two windows show what each camera detects (handle green, paper_bag blue, a red NO HANDLE when none). Keys:
   G  measure the handle with both cameras, fuse them (they must agree), plan pre -> through -> up -> joint 4 tilted up -> back, check every leg
      against the free-space map, print it. Moves nothing.      E  drive the planned legs (needs --live, a plan from the last 60 s, arm/health ok)
   X  freeze the arm where it is (cancels the trajectory)      Q / Esc  quit
At `pre` the handle is measured again; a handle that moved more than 4 cm aborts, 1-4 cm shifts the remaining legs. The OAK has no depth inside ~0.36 m, so
at `pre` it may drop out: then only the RealSense measures and that is printed. Does not touch the gripper (leave it as it is). IDEAL CASE: untested on the arm."""
import argparse
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from arm_control.free_map import JOINTS
from arm_control.hand_eye import box_depth_m, clipped_at_side, fixed_cam_point, load, upright_pixel_to_arm
from arm_control.hang import fuse, plan_hang
from arm_control.ik import map_limits
from arm_control.motion import Refused, plan_route, schedule
from arm_control.omx_fk import Arm
from arm_control.free_map import FreeMap
from arm_control.path_check import default_map
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from object_detection_msgr.msg import ObjectArray
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data as Q
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint
from yolo11_common.base_node import image_to_bgr

HERE = os.path.dirname(os.path.realpath(__file__))
PARAMS = os.path.join(HERE, '..', '..', 'src', 'framework_bringup', 'param', 'extensions.yaml')
ACTION = '/arm_controller/follow_joint_trajectory'
COLOURS = {'handle': (0, 255, 0), 'paper_bag': (255, 128, 0)}

ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
ap.add_argument('--live', action='store_true')
ap.add_argument('--oak-objects', default='/arm_eye/objects')
ap.add_argument('--oak-depth', default='/arm_cam/stereo/image_raw')
ap.add_argument('--oak-image', default='/arm_cam/rgb/image_raw')
ap.add_argument('--rs-objects', default='/objects')
ap.add_argument('--rs-depth', default='/camera/camera/aligned_depth_to_color/image_raw')
ap.add_argument('--rs-info', default='/camera/camera/aligned_depth_to_color/camera_info')
ap.add_argument('--rs-image', default='/camera/camera/color/image_raw')
ap.add_argument('--pitch-deg', type=float, default=10.0, help='finger angle above horizontal while going through the loop')
ap.add_argument('--tilt-deg', type=float, default=15.0, help='how far joint 4 turns the fingers up after the lift')
ap.add_argument('--pre', type=float, default=0.08)
ap.add_argument('--through', type=float, default=0.05)
ap.add_argument('--lift', type=float, default=0.04)
ap.add_argument('--agree', type=float, default=0.03, help='max distance (m) between the two cameras\' handle points')
ap.add_argument('--rate', type=float, default=0.03, help='rad/s on the joint that travels furthest (validated 0.03)')
args = ap.parse_args()
if not 0 < args.rate <= 0.08:
    raise SystemExit('--rate must be in (0, 0.08]')
cfg = yaml.safe_load(open(PARAMS))['arm_extension_node']['ros__parameters']
WS_MIN, WS_MAX, FIXED_XYZ = cfg['workspace_min'], cfg['workspace_max'], cfg['fixed_cam_xyz']

rclpy.init()
n = Node('hang_bag')
S = {}      # topic key -> (message, time received)
for key, typ, topic in (('oak_obj', ObjectArray, args.oak_objects), ('oak_depth', Image, args.oak_depth), ('oak_img', Image, args.oak_image),
                        ('rs_obj', ObjectArray, args.rs_objects), ('rs_depth', Image, args.rs_depth), ('rs_img', Image, args.rs_image),
                        ('rs_info', CameraInfo, args.rs_info)):
    n.create_subscription(typ, topic, lambda m, k=key: S.__setitem__(k, (m, time.monotonic())), Q)
n.create_subscription(JointState, '/joint_states', lambda m: S.__setitem__('js', (m, time.monotonic())), 10)
n.create_subscription(String, 'arm/health', lambda m: S.__setitem__('health', (m, time.monotonic())),
                      QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
traj = ActionClient(n, FollowJointTrajectory, ACTION)
arm = Arm()
S_TOPICS = {'oak_img': args.oak_image, 'rs_img': args.rs_image}
st = {'msg': 'press G to measure and plan', 'plan': None, 'plan_t': 0.0, 'gh': None, 'busy': False, 'last': {}}


def fresh(key, age=1.0):
    return S[key][0] if key in S and time.monotonic() - S[key][1] <= age else None


def joints():
    m = fresh('js')
    d = dict(zip(m.name, m.position)) if m else {}
    return {j: d[j] for j in JOINTS} if all(j in d for j in JOINTS) else None


def depth_of(m):
    return np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width)


def best_handle(objs):
    hits = [o for o in objs.objects if o.label == 'handle' and not clipped_at_side((o.x_min, o.y_min, o.x_max, o.y_max), objs.image_width)] if objs else []
    return max(hits, key=lambda o: o.confidence) if hits else None


def measure(q):
    """{'oak': xyz|None, 'realsense': xyz|None}, texts: the handle in the arm frame from each camera."""
    out, why = {'oak': None, 'realsense': None}, {}
    o, d = fresh('oak_obj'), fresh('oak_depth')
    h = best_handle(o)
    if not (o and d and h):
        why['oak'] = 'no handle seen' if o and d else 'no fresh detections/depth'
    elif q is None:
        why['oak'] = 'no joint states'
    else:
        z = box_depth_m(depth_of(d), (h.x_min, h.y_min, h.x_max, h.y_max), o.image_width, o.image_height, load()[2], frac=1.0)
        if z is None:
            why['oak'] = 'no depth on the handle (the OAK is blind inside ~0.36 m)'
        else:
            out['oak'] = upright_pixel_to_arm(arm, q, (h.x_min + h.x_max) / 2, (h.y_min + h.y_max) / 2, z, o.image_width, o.image_height)
    o, d, info = fresh('rs_obj'), fresh('rs_depth'), fresh('rs_info', 5.0)
    h = best_handle(o)
    if not (o and d and info and h):
        why['realsense'] = 'no handle seen' if o and d and info else 'no fresh detections/depth/camera_info'
    else:
        z = box_depth_m(depth_of(d), (h.x_min, h.y_min, h.x_max, h.y_max), o.image_width, o.image_height, 0, frac=1.0)
        if z is None:
            why['realsense'] = 'no depth on the handle'
        else:
            s = info.width / o.image_width      # intrinsics are for the depth image size
            out['realsense'] = fixed_cam_point(((h.x_min + h.x_max) / 2) * s, ((h.y_min + h.y_max) / 2) * s, z, (info.k[0], info.k[4], info.k[2], info.k[5]), FIXED_XYZ)
    return out, why


def models():
    path = default_map()
    if path is None:
        raise Refused('no free-space map (~/arm_free_space*.npz)')
    return FreeMap.load(path)


def build(p):
    """(plan, legs) for a handle at p from where the arm is now: every leg is checked against the free-space map BEFORE anything moves."""
    q = joints()
    if q is None:
        raise Refused('no fresh /joint_states')
    plan = plan_hang(arm, q, p, map_limits(models()), WS_MIN, WS_MAX, math.radians(args.pitch_deg), math.radians(args.tilt_deg), args.pre, args.through, args.lift)
    cur, legs = q, []
    for name, goal in plan:
        legs.append((name, plan_route(cur, goal)))
        cur = goal
    return plan, legs


def do_plan():
    q = joints()
    if q is None:
        raise Refused('no fresh /joint_states')
    pts, why = measure(q)
    st['last'] = {k: (None if v is None else np.round(v, 3).tolist()) for k, v in pts.items()}
    try:
        p, note = fuse(pts, args.agree)
    except Refused as e:
        raise Refused(f'{e} [{"; ".join(f"{k}: {w}" for k, w in why.items())}]')
    plan, legs = build(p)
    secs = sum(schedule(r, args.rate)[-1][1] for _, r in legs)
    return p, note, plan, legs, secs


def drive(points, label):
    """Send one checked leg and wait for it; raises on a rejected goal, an overrun, a freeze (X) or an arm that did not arrive."""
    sched = schedule(points, args.rate)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(JOINTS)
    for k, (pos, t) in enumerate(sched):
        last = k == len(sched) - 1
        goal.trajectory.points.append(JointTrajectoryPoint(positions=pos, velocities=[0.0] * 4 if last else [], accelerations=[0.0] * 4 if last else [],
                                                           time_from_start=Duration(sec=int(t), nanosec=int((t % 1) * 1e9))))
    if not traj.wait_for_server(2.0):
        raise RuntimeError('no arm_controller follow_joint_trajectory server')
    got, fin = threading.Event(), threading.Event()
    box = {}
    traj.send_goal_async(goal).add_done_callback(lambda f: (box.__setitem__('gh', f.result()), got.set()))
    if not got.wait(5.0) or not box['gh'].accepted:
        raise RuntimeError(f'{label}: trajectory rejected')
    st['gh'] = box['gh']
    box['gh'].get_result_async().add_done_callback(lambda f: (box.__setitem__('res', f.result()), fin.set()))
    if not fin.wait(sched[-1][1] + 15.0):
        box['gh'].cancel_goal_async()
        raise RuntimeError(f'{label}: overran its {sched[-1][1]:.0f} s schedule, cancelled')
    st['gh'] = None
    q = joints()
    if st.get('stop') or q is None or max(abs(q[j] - points[-1][j]) for j in JOINTS) > 0.05:
        raise RuntimeError(f'{label}: stopped or did not arrive (X pressed, or blocked)')


def run(legs, p0):
    try:
        st['busy'], st['stop'] = True, False
        for i, (name, route) in enumerate(legs):
            st['msg'] = f'driving to {name} ({i + 1}/{len(legs)}), X = freeze'
            print(st['msg'], flush=True)
            drive(route, name)
            if name == 'pre':      # look again from close: the base camera always, the OAK when it still has depth
                pts, _ = measure(joints())
                seen = {k: np.asarray(v) for k, v in pts.items() if v is not None}
                if not seen:
                    raise RuntimeError('lost the handle at the pre pose (no camera measures it): arm held here')
                p1 = np.mean(list(seen.values()), axis=0)
                shift = float(np.linalg.norm(p1 - p0))
                print(f'at pre: handle measured by {sorted(seen)}, moved {shift * 100:.1f} cm', flush=True)
                if shift > 0.04:
                    raise RuntimeError(f'the handle moved {shift * 100:.1f} cm (> 4 cm): arm held at pre, nothing hooked')
                if shift > 0.01:
                    legs[i + 1:] = build(p1)[1][1:]      # the rest of the legs again, for the handle where it really is
        st['msg'] = 'DONE: bag should hang on the arm. Check it by hand before moving anything else'
    except Exception as e:      # noqa: BLE001 - any failure leaves the arm held where it is
        st['msg'] = f'STOPPED: {e}'
    finally:
        st['busy'], st['gh'] = False, None
    print(st['msg'], flush=True)


def health_ok():
    m = fresh('health', 5.0)
    try:
        import json
        return bool(m) and bool(json.loads(m.data).get('ok'))
    except ValueError:
        return False


def show(title, img_key, obj_key, rotate=False):
    m = fresh(img_key, 2.0)
    if m is None:      # the window still opens, so a missing driver is visible
        img = np.zeros((240, 640, 3), np.uint8)
        cv2.putText(img, 'NO IMAGE: is the camera driver running?', (10, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(img, S_TOPICS[img_key], (10, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 1)
        cv2.imshow(title, img)
        return
    img = image_to_bgr(m)
    if rotate:
        img = cv2.rotate(img, cv2.ROTATE_180)
    o = fresh(obj_key)
    sx = img.shape[1] / o.image_width if o else 1.0
    got = {}
    for ob in (o.objects if o else []):
        c = COLOURS.get(ob.label, (200, 200, 200))
        p0, p1 = (int(ob.x_min * sx), int(ob.y_min * sx)), (int(ob.x_max * sx), int(ob.y_max * sx))
        cv2.rectangle(img, p0, p1, c, 2)
        cv2.putText(img, f'{ob.label} {ob.confidence:.2f}', (p0[0], max(14, p0[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
        got[ob.label] = True
    for i, lab in enumerate(('handle', 'paper_bag')):
        cv2.putText(img, f'{lab}: ' + ('seen' if lab in got else 'NO ' + lab.upper()), (10, 56 + 26 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    COLOURS[lab] if lab in got else (0, 0, 255), 2)
    cv2.putText(img, st['msg'][:90], (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    cv2.imshow(title, img)


print('G = measure + plan (moves nothing)   E = drive (needs --live)   X = freeze   Q = quit', flush=True)
try:
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.03)
        show('OAK on the gripper (eye-in-hand)', 'oak_img', 'oak_obj', rotate=True)
        show('RealSense on the base (eye-to-hand)', 'rs_img', 'rs_obj')
        k = cv2.waitKey(1) & 0xFF
        if k in (ord('q'), 27):
            break
        if k in (ord('x'), ord('X')):
            st['stop'] = True
            if st['gh'] is not None:
                st['gh'].cancel_goal_async()
            st['msg'] = 'X: freeze sent'
        if k in (ord('g'), ord('G')) and not st['busy']:
            try:
                p, note, plan, legs, secs = do_plan()
                st.update(plan=(p, plan, legs), plan_t=time.monotonic())
                st['msg'] = f'PLAN OK: handle {np.round(p, 3).tolist()} ({note}), {secs:.0f} s at {args.rate} rad/s. ' + ('E to drive' if args.live else 'dry run (no --live)')
                print(st['msg'], f'\n  OAK {st["last"].get("oak")}  RealSense {st["last"].get("realsense")}', flush=True)
                for name, q in plan:
                    print(f'  {name:10s} ' + ' '.join(f'{j[-1]}={q[j]:+.2f}' for j in JOINTS), flush=True)
            except (Refused, RuntimeError) as e:
                st['plan'], st['msg'] = None, f'NO PLAN: {e}'
                print(st['msg'], flush=True)
        if k in (ord('e'), ord('E')) and not st['busy']:
            if not args.live:
                st['msg'] = 'dry run: start with --live to drive'
            elif st['plan'] is None or time.monotonic() - st['plan_t'] > 60 or not health_ok():
                st['msg'] = 'NOT DRIVING: press G first (plan under 60 s old) and arm/health must be ok'
            else:
                p, plan, legs = st['plan']
                st['plan'] = None
                threading.Thread(target=run, args=(legs, p), daemon=True).start()
finally:
    if st['gh'] is not None:
        st['gh'].cancel_goal_async()
    cv2.destroyAllWindows()
    rclpy.shutdown()
