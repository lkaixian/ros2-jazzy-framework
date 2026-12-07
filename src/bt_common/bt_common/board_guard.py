"""safety/board_stop (Bool): True while a yellow board is in the RealSense colour picture, for the cmd_vel mux to stop all motion until the board is taken away.
Competition rule: the referee shows a yellow board, the robot stays still while it is visible and carries on only after it is gone. Additive like person_guard: no
picture yet = False (the lidar guards and the bumper still apply); a picture that stops coming while the board was seen keeps the stop."""
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

YELLOW_LO, YELLOW_HI = (18, 110, 110), (36, 255, 255)      # OpenCV HSV (H 0-179): yellow card, not the orange/brown of skin or wood


def yellow_board(bgr, min_frac=0.03, min_fill=0.6):
    """True when one yellow blob covers at least min_frac of the picture and fills min_fill of its tilted bounding rectangle (a board, not a yellow shirt edge
    or a sliver). shortcut: colour + size + shape only, no text on the board; a yellow object that big and square in view counts too."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.morphologyEx(cv2.inRange(hsv, YELLOW_LO, YELLOW_HI), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in cnts:
        area = cv2.contourArea(c)
        (_, _), (w, h), _ = cv2.minAreaRect(c)
        if area >= min_frac * bgr.shape[0] * bgr.shape[1] and w * h > 0 and area / (w * h) >= min_fill:
            return True
    return False


class BoardState:
    """Stop after `hold` frames in a row with the board; go only after `clear_sec` seconds without it (one missed frame must not release the robot)."""

    def __init__(self, hold=3, clear_sec=1.5):
        self.hold, self.clear_sec, self.hits, self.seen_t, self.stopped = hold, clear_sec, 0, None, False

    def update(self, seen, now):
        if seen:
            self.hits += 1
            self.seen_t = now
            if self.hits >= self.hold:
                self.stopped = True
        else:
            self.hits = 0
            if self.stopped and now - self.seen_t >= self.clear_sec:
                self.stopped = False
        return self.stopped


def to_bgr(m):
    """sensor_msgs/Image rgb8 or bgr8 -> BGR array, None for any other encoding."""
    if m.encoding not in ('rgb8', 'bgr8'):
        return None
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return a[:, :, ::-1] if m.encoding == 'rgb8' else a


class BoardGuard(Node):
    def __init__(self):
        super().__init__('board_guard_node')
        for k, v in dict(image_topic='/camera/camera/color/image_raw', min_frac=0.03, min_fill=0.6, hold_frames=3, clear_sec=1.5, rate_hz=10.0).items():
            self.declare_parameter(k, v)
        self.p = lambda k: self.get_parameter(k).value
        self.state = BoardState(self.p('hold_frames'), self.p('clear_sec'))
        self.last, self.was, self.bad_encoding = 0.0, False, False
        self.create_subscription(Image, self.p('image_topic'), self._on, qos_profile_sensor_data)
        self.pub = self.create_publisher(Bool, 'safety/board_stop', 5)
        self.create_timer(1.0 / self.p('rate_hz'), self._tick)

    def _on(self, m):
        now = time.monotonic()
        if now - self.last < 1.0 / self.p('rate_hz'):
            return
        self.last = now
        img = to_bgr(m)
        if img is None:
            if not self.bad_encoding:
                self.get_logger().error(f'colour image encoding {m.encoding!r} is not rgb8/bgr8: the yellow board is NOT watched')
                self.bad_encoding = True
            return
        small = cv2.resize(img, (320, max(1, 320 * m.height // m.width)))      # the board is large: 320 px wide is plenty
        self.state.update(yellow_board(small, self.p('min_frac'), self.p('min_fill')), now)

    def _tick(self):
        hit = self.state.stopped
        if hit != self.was:
            self.get_logger().warn('yellow board seen: all motion stopped' if hit else 'yellow board gone: motion allowed')
            self.was = hit
        self.pub.publish(Bool(data=bool(hit)))


def main(args=None):
    rclpy.init(args=args)
    node = BoardGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
