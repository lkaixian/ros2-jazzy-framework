#!/usr/bin/env python3
"""What does the ARM camera see?  Publishes /arm/view: the arm camera (turned upright) with the faces the yolo-face detector finds boxed: GREEN = big enough to describe/enroll
(>= 60 px wide), ORANGE = too small / too far. The footer says how many faces and how fresh the detections are.
    ros2 run rqt_image_view rqt_image_view /arm/view        (tools/start.sh edu_reception --rviz opens it for you)"""
import time

import cv2
import rclpy
from face_recognition_msgr.msg import FaceArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from yolo11_common.base_node import bgr_to_image, image_to_bgr

MIN_PX = 60


class ArmView(Node):
    def __init__(self):
        super().__init__('arm_view')
        self.faces, self.t = None, 0.0
        self.pub = self.create_publisher(Image, 'arm/view', 1)
        self.create_subscription(FaceArray, 'faces_arm', lambda m: (setattr(self, 'faces', m), setattr(self, 't', time.monotonic())), 10)
        self.create_subscription(Image, '/arm_cam/rgb/image_raw', self.draw, qos_profile_sensor_data)

    def draw(self, msg):
        frame = cv2.rotate(image_to_bgr(msg), cv2.ROTATE_180)      # the arm camera is mounted upside down
        f, age, big = self.faces, time.monotonic() - self.t, 0
        if f is not None and f.image_width:
            sx, sy = frame.shape[1] / f.image_width, frame.shape[0] / f.image_height
            for x in f.faces:
                w = x.x_max - x.x_min
                ok = w >= MIN_PX
                big += ok
                col = (0, 220, 0) if ok else (0, 165, 255)
                a, b = (int(x.x_min * sx), int(x.y_min * sy)), (int(x.x_max * sx), int(x.y_max * sy))
                cv2.rectangle(frame, a, b, col, 4 if ok else 2)
                cv2.putText(frame, f'{"FACE" if ok else "too small"} {int(w)} px', (a[0], max(18, a[1] - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        foot = f'arm camera: {big} usable face(s)' if f is not None and age < 3.0 else 'no face detections from the arm camera (faces_arm silent)'
        cv2.putText(frame, foot, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255) if big else (0, 165, 255), 2)
        self.pub.publish(bgr_to_image(frame, msg.header))


def main():
    rclpy.init()
    rclpy.spin(ArmView())


if __name__ == '__main__':
    main()
