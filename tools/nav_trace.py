#!/usr/bin/env python3
"""Where does a Nav2 drive stall?  Run it in a second terminal while a NavigateToPlace/NavigateToPose leg is going (it only listens, never publishes):

    python3 tools/nav_trace.py [seconds=45]

Once a second it prints the speed (|v| m/s, |w| rad/s) at every stage of the chain
    controller -> cmd_vel_nav -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> nav2/cmd_vel -> cmd_vel_mux -> cmd_vel -> wheels (odom)
plus the collision_monitor state and the mux state, then names the first stage that lost the motion. Send me the whole printout."""
import sys
import time

import rclpy
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import String

STAGES = ['cmd_vel_nav', 'cmd_vel_smoothed', 'nav2/cmd_vel', 'cmd_vel']      # the order the command travels
MOVING = 0.03                                                                 # m/s or rad/s that counts as "commanded"


def verdict(rows):
    """rows: [{stage: (v, w), ..., 'odom': (v, w), 'cm': str, 'mux': str}] one per second -> a sentence naming where the motion got lost."""
    out = []
    for stage_from, stage_to in zip(STAGES, STAGES[1:] + ['odom']):
        n = sum(1 for r in rows if max(r[stage_from]) > MOVING and max(r[stage_to]) <= MOVING)
        if n:
            why = {'cmd_vel_smoothed': 'velocity_smoother', 'nav2/cmd_vel': 'collision_monitor (state: %s)' % ','.join(sorted({r['cm'] for r in rows if r['cm'] != 'DO_NOTHING'}) or ['none seen']),
                   'cmd_vel': 'cmd_vel_mux (state: %s)' % ','.join(sorted({r['mux'] for r in rows})), 'odom': 'the base: commanded but the wheels did not move'}[stage_to]
            out.append(f'{n} s with motion at {stage_from} and none at {stage_to}: {why}')
    if not any(max(r['cmd_vel_nav']) > MOVING for r in rows):
        out.append('the controller itself commanded (almost) nothing: Nav2 is not trying to move (look at the controller_server log: rotation shim, progress checker, no path)')
    return out or ['every stage that was commanded also moved: the drive was not stalled in this window']


class Trace(Node):
    def __init__(self):
        super().__init__('nav_trace')
        self.cur = {s: (0.0, 0.0) for s in STAGES + ['odom']}
        self.peak = {s: [0.0, 0.0] for s in self.cur}
        self.cm, self.mux = 'DO_NOTHING', ''
        for s in STAGES:
            self.create_subscription(Twist, s, lambda m, s=s: self._twist(s, m.linear.x, m.angular.z), 10)
        self.create_subscription(Odometry, 'odom', lambda m: self._twist('odom', m.twist.twist.linear.x, m.twist.twist.angular.z), qos_profile_sensor_data)
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state', self._cm, 10)
        self.create_subscription(String, 'safety/stop_state', lambda m: setattr(self, 'mux', m.data[:40]), QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _twist(self, s, v, w):
        self.peak[s] = [max(self.peak[s][0], abs(v)), max(self.peak[s][1], abs(w))]

    def _cm(self, m):
        names = {0: 'DO_NOTHING', 1: 'STOP', 2: 'SLOWDOWN', 3: 'APPROACH', 4: 'LIMIT'}
        self.cm = names.get(m.action_type, str(m.action_type)) + (f':{m.polygon_name}' if m.action_type else '')

    def row(self):
        r = {s: tuple(p) for s, p in self.peak.items()}
        r['cm'], r['mux'] = self.cm, self.mux
        self.peak = {s: [0.0, 0.0] for s in self.peak}
        self.cm = 'DO_NOTHING'
        return r


def main():
    secs = int(sys.argv[1]) if len(sys.argv) > 1 else 45
    rclpy.init()
    n, rows, end = Trace(), [], time.monotonic() + secs
    print(f'{"t":>3} ' + ' '.join(f'{s:>18}' for s in STAGES + ['odom']) + '   collision_monitor / mux')
    t = 0
    while time.monotonic() < end and rclpy.ok():
        stop = time.monotonic() + 1.0
        while time.monotonic() < stop:
            rclpy.spin_once(n, timeout_sec=0.05)
        r = n.row()
        rows.append(r)
        t += 1
        print(f'{t:>3} ' + ' '.join(f'{r[s][0]:>8.2f} {r[s][1]:>8.2f} ' for s in STAGES + ['odom']) + f'  {r["cm"]} / {r["mux"]}', flush=True)
    print('\nverdict:')
    for line in verdict(rows):
        print(' -', line)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
