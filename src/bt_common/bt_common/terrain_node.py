"""terrain/state: 'flat' | 'slope' | 'step' | 'hole' | 'unknown' from the depth camera (bt_common.terrain), for the cmd_vel mux to slow or stop for."""
import json
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from bt_common import terrain


class TerrainNode(Node):
    def __init__(self):
        super().__init__('terrain_node')
        for k, v in dict(depth_topic='/camera/camera/depth/image_rect_raw', info_topic='/camera/camera/depth/camera_info', rate_hz=5.0,
                         baseline_frames=8, min_height_m=0.3, max_height_m=1.5, step_m=0.04, hole_m=0.06, slope_deg=4.0).items():
            self.declare_parameter(k, v)
        self.p = lambda k: self.get_parameter(k).value
        self.k, self.base, self.learn, self.last_t = None, None, [], 0.0
        self.create_subscription(CameraInfo, self.p('info_topic'), lambda m: setattr(self, 'k', (m.k[0], m.k[4], m.k[2], m.k[5])), 1)
        self.create_subscription(Image, self.p('depth_topic'), self._on_depth, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, 'terrain/state', 5)

    def _on_depth(self, m):
        now = time.monotonic()
        if self.k is None or now - self.last_t < 1.0 / self.p('rate_hz') or m.encoding != '16UC1':
            return
        self.last_t = now
        depth = np.frombuffer(m.data, dtype=np.uint16).reshape(m.height, m.step // 2)[:, :m.width] * 0.001
        pts = terrain.strip_points(depth, *self.k)
        if self.base is None:      # the robot starts on flat floor: the first plausible frames are the baseline (kept as the median)
            plane = terrain.fit_plane(pts)
            if plane is not None and self.p('min_height_m') < terrain.height(plane) < self.p('max_height_m'):
                self.learn.append(plane)
            if len(self.learn) >= self.p('baseline_frames'):
                self.base = tuple(float(x) for x in np.median(np.array(self.learn), axis=0))
                self.get_logger().info(f'floor baseline learned: camera {terrain.height(self.base):.2f} m above the floor (start the robot on flat ground)')
            return
        state, tilt, dist = terrain.classify(pts, self.base, self.p('step_m'), self.p('hole_m'), self.p('slope_deg'))
        self.pub.publish(String(data=json.dumps({'state': state, 'slope_deg': round(tilt, 1), 'dist_m': None if dist is None else round(dist, 2), 't': time.time()})))


def main(args=None):
    rclpy.init(args=args)
    node = TerrainNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
