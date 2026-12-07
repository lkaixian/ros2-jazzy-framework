"""safety/person_ahead (Bool): True while a person closer than `stop_m` is in the robot's forward path, for the cmd_vel mux to allow no forward motion.
Reads persons_ranged (distance_m from the RealSense depth). Additive: no fresh persons message = False (the lidar guards and the bumper still apply)."""
import time

import rclpy
from person_detection_msgr.msg import PersonArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool


def person_ahead(persons, image_width, stop_m=1.2, half_band=0.3):
    """persons: [(x_min, x_max, distance_m)] in pixels/metres. True when one is within stop_m (distance 0 = unknown, ignored) and its box overlaps the
    centre band (half_band of the image width each side of the middle: the robot's path plus a margin)."""
    lo, hi = image_width * (0.5 - half_band), image_width * (0.5 + half_band)
    return any(0.0 < d <= stop_m and x1 > lo and x0 < hi for x0, x1, d in persons)


class PersonGuard(Node):
    def __init__(self):
        super().__init__('person_guard_node')
        for k, v in dict(persons_topic='persons_ranged', stop_m=1.2, half_band=0.3, stale_sec=0.5, rate_hz=10.0).items():
            self.declare_parameter(k, v)
        self.p = lambda k: self.get_parameter(k).value
        self.msg, self.t, self.was = None, 0.0, False
        self.create_subscription(PersonArray, self.p('persons_topic'), self._on, 10)
        self.pub = self.create_publisher(Bool, 'safety/person_ahead', 5)
        self.create_timer(1.0 / self.p('rate_hz'), self._tick)

    def _on(self, m):
        self.msg, self.t = m, time.monotonic()

    def _tick(self):
        fresh = self.msg is not None and time.monotonic() - self.t < self.p('stale_sec')
        hit = fresh and person_ahead([(q.x_min, q.x_max, q.distance_m) for q in self.msg.persons], self.msg.image_width,
                                     self.p('stop_m'), self.p('half_band'))
        if hit != self.was:
            self.get_logger().warn('person in the path: no forward motion' if hit else 'path clear')
            self.was = hit
        self.pub.publish(Bool(data=bool(hit)))


def main(args=None):
    rclpy.init(args=args)
    node = PersonGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
