#!/usr/bin/env python3
"""Where is the lidar on the robot?  Measures base_to_laser x / y from ONE turn in place (the mount in param/navigation.yaml is a hand measurement, +-2 cm).

  ros2 launch framework_bringup sensors.launch.py enable_camera:=false     # lidar + the Kobuki driver running (the robot must be able to turn)
  python3 tools/lidar_offset.py                                            # then follow the prompts: Enter, turn 60-90 degrees with teleop, stop, Enter

Why it works: when the robot turns about its own centre, every scan point moves as if the lidar had turned about that centre. Matching the scan
before the turn to the scan after (ICP) gives the turn angle and the centre of the turn in the lidar frame; that centre is the base origin, so the
lidar is where that centre is not. Point it at a room with corners or furniture (a single flat wall cannot be matched), nothing moving, and every
return within 0.5 m is ignored (the robot's own standoffs turn with it and would pull the answer to zero).
Prints the x / y to put in param/navigation.yaml (base_to_laser) and how well the two scans matched, and compares the turn angle with the odometry
(a Kobuki that turns 5 % less than it says makes AMCL drift on every turn). It changes no file. shortcut: point-to-point ICP, 2D, no outlier model.
"""
import argparse
import math
import sys
import threading
import time

import numpy as np


def scan_points(ranges, angle_min, angle_inc, rmin=0.5, rmax=6.0):
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(len(r)) * angle_inc
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def icp(a, b, phi0, iters=60, keep=0.8):
    """R, t, rms with  a ~ R b + t  (b = the scan after the turn, a = before). Start from the odometry's turn angle and no shift."""
    R, t = rot(phi0), np.zeros(2)
    rms = float('inf')
    for k in range(iters):
        bt = b @ R.T + t
        d2 = ((bt[:, None, :] - a[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        d = np.sqrt(d2[np.arange(len(b)), j])
        gate = max(0.05, 0.5 * 0.9 ** k)                       # the match distance shrinks as the fit improves
        sel = np.argsort(d)[:max(10, int(keep * len(d)))]
        sel = sel[d[sel] < gate]
        if len(sel) < 10:
            raise ValueError('too few matching points: not enough shape in view, or the robot did not stay still')
        pa, pb = a[j[sel]], b[sel]
        ca, cb = pa.mean(0), pb.mean(0)
        u, _, vt = np.linalg.svd((pb - cb).T @ (pa - ca))
        R = (u @ vt).T
        if np.linalg.det(R) < 0:
            vt[-1] *= -1
            R = (u @ vt).T
        t = ca - R @ cb
        rms = float(np.sqrt((d[sel] ** 2).mean()))
    return R, t, rms


def lidar_in_base(R, t, lidar_yaw):
    """Lidar position (x, y) in the base frame, the turn angle (rad) and the turn centre in the lidar frame."""
    phi = math.atan2(R[1, 0], R[0, 0])
    if abs(phi) < math.radians(20):
        raise ValueError(f'turned only {math.degrees(phi):.0f} deg: turn at least 40 deg, the centre is not defined for a small turn')
    c = np.linalg.solve(np.eye(2) - R, t)                      # t = (I - R) c, c = the turn centre (base origin) in the lidar frame
    return -rot(lidar_yaw) @ c, phi, c


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--scan', default='scan', help='RAW scan topic (not scan_filtered)')
    ap.add_argument('--odom', default='odom')
    ap.add_argument('--lidar-yaw', type=float, default=math.pi, help='base_to_laser yaw (rad), 3.1416 = lidar 0 deg points to the rear')
    ap.add_argument('--current', type=float, nargs=2, metavar=('X', 'Y'), default=(0.15, 0.0), help='the x y now in navigation.yaml, to compare')
    args = ap.parse_args()
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node, last = Node('lidar_offset'), {}
    node.create_subscription(LaserScan, args.scan, lambda m: last.__setitem__('scan', (time.monotonic(), m)), qos_profile_sensor_data)
    node.create_subscription(Odometry, args.odom, lambda m: last.__setitem__('yaw', math.atan2(
        2 * (m.pose.pose.orientation.w * m.pose.pose.orientation.z), 1 - 2 * m.pose.pose.orientation.z ** 2)), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def grab(prompt):
        input(prompt)
        time.sleep(0.5)
        t, m = last.get('scan', (0, None))
        if m is None or time.monotonic() - t > 1.0 or 'yaw' not in last:
            sys.exit(f'no fresh {args.scan} / {args.odom}: is the lidar and the base driver running?')
        return scan_points(m.ranges, m.angle_min, m.angle_increment), last['yaw']

    a, ya = grab('Robot still, facing a room with corners or furniture. Press Enter to take scan 1: ')
    b, yb = grab('Now turn 60-90 degrees IN PLACE (teleop), stop, hands off. Press Enter to take scan 2: ')
    dyaw = math.atan2(math.sin(yb - ya), math.cos(yb - ya))
    R, t, rms = icp(a, b, dyaw)
    (x, y), phi, _ = lidar_in_base(R, t, args.lidar_yaw)
    print(f'\nturn angle: scan match {math.degrees(phi):.1f} deg, odometry {math.degrees(dyaw):.1f} deg  ->  odometry turns {100 * dyaw / phi:.1f} % of the real angle')
    print(f'match quality: rms {100 * rms:.1f} cm over {len(a)} / {len(b)} points' + ('   (POOR: do not trust it, repeat in a room with more shape)' if rms > 0.03 else ''))
    print(f'lidar position in base: x = {x:.3f} m, y = {y:.3f} m   (navigation.yaml now: x = {args.current[0]:.3f}, y = {args.current[1]:.3f};'
          f' difference {100 * (x - args.current[0]):+.1f} / {100 * (y - args.current[1]):+.1f} cm)')
    print('repeat once or twice (turn the other way too): the answers should agree within 1 cm. Then set base_to_laser x / y in param/navigation.yaml.')


if __name__ == '__main__':
    main()
