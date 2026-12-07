#!/usr/bin/env python3
"""Does the robot see a raised hand?  Publishes /wave/view: the RealSense picture with every person boxed; a person whose hand is held up or waving
(the same test IsPersonWaving raised=true uses) gets a thick GREEN box and "HAND UP id N"; everyone else is grey. The footer says how many hands are up.
    ros2 run rqt_image_view rqt_image_view /wave/view        (tools/start.sh task restaurant --rviz opens it next to rviz2)"""
import time
from collections import defaultdict, deque

import cv2
import rclpy
from person_detection_msgr.msg import PersonArray
from pose_extension import gestures
from pose_extension.stop import hand_raised
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from yolo11_common.base_node import bgr_to_image, image_to_bgr

WINDOW_SEC = 1.5


class WaveView(Node):
    def __init__(self):
        super().__init__('wave_view')
        self.persons, self.hist = None, defaultdict(lambda: deque(maxlen=120))
        self.pub = self.create_publisher(Image, 'wave/view', 1)
        self.create_subscription(PersonArray, 'persons', self.on_persons, 10)
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.draw, qos_profile_sensor_data)

    def on_persons(self, m):
        self.persons, now = m, time.monotonic()
        for p in m.persons:
            if len(p.keypoints_x) == len(p.keypoints_y) == len(p.keypoints_conf) > 0:
                self.hist[p.track_id].append((now, list(zip(p.keypoints_x, p.keypoints_y, p.keypoints_conf))))

    def hand_up(self, tid):
        now = time.monotonic()
        h = [(t, k) for t, k in self.hist.get(tid, ()) if now - t <= WINDOW_SEC]
        return bool(h) and (gestures.waving(h) or gestures.hand_up_held(h, hand_raised))

    def draw(self, msg):
        frame, pm, up = image_to_bgr(msg), self.persons, 0
        if pm is not None and pm.image_width:
            sx, sy = frame.shape[1] / pm.image_width, frame.shape[0] / pm.image_height
            for p in pm.persons:
                on = self.hand_up(p.track_id)
                up += on
                col = (0, 220, 0) if on else (200, 200, 200)
                a, b = (int(p.x_min * sx), int(p.y_min * sy)), (int(p.x_max * sx), int(p.y_max * sy))
                cv2.rectangle(frame, a, b, col, 6 if on else 1)
                cv2.putText(frame, f'HAND UP id {p.track_id}' if on else f'id {p.track_id}', (a[0], max(18, a[1] - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9 if on else 0.5, col, 2)
        cv2.putText(frame, f'{up} hand(s) up' if pm is not None else 'no person detections (persons silent)', (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 220, 0) if up else (255, 255, 255), 2)
        self.pub.publish(bgr_to_image(frame, msg.header))


def main():
    rclpy.init()
    rclpy.spin(WaveView())


if __name__ == '__main__':
    main()
