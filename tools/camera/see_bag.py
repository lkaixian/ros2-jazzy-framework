#!/usr/bin/env python3
"""What does the detector call the bag?  Hold the bag where the robot will see it, then (camera running: the task, or `ros2 launch framework_bringup sensors.launch.py enable_lidar:=false`):
    python3 tools/camera/see_bag.py [conf=0.05] [arm]      # arm = the arm camera (needs tools/arm/arm_eye.sh or enable_oak:=true; image turned upright)
Takes one RealSense colour frame, runs yolo26s (or $OBJECT_MODEL, e.g. models/paperbag.pt) on it with a LOW confidence and prints EVERY box (label, confidence, size, distance from the image centre),
and saves the annotated picture to /tmp/see_bag.jpg. The task needs the bag as handbag / backpack / suitcase at conf >= 0.4 (param/perception.yaml)."""
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from yolo11_common.base_node import image_to_bgr

arm = 'arm' in sys.argv[1:]
nums = [a for a in sys.argv[1:] if a != 'arm']
conf = float(nums[0]) if nums else 0.05
rclpy.init()
n, got = Node('see_bag'), []
topic = '/arm_cam/rgb/image_raw' if arm else '/camera/camera/color/image_raw'
n.create_subscription(Image, topic, got.append, qos_profile_sensor_data)
t = time.time()
while not got and time.time() - t < 15:
    rclpy.spin_once(n, timeout_sec=0.2)
if not got:
    sys.exit(f'no picture on {topic}: is the camera running?')
from ultralytics import YOLO      # noqa: E402
import cv2      # noqa: E402
frame = image_to_bgr(got[-1])
if arm:
    frame = cv2.rotate(frame, cv2.ROTATE_180)      # the arm camera is mounted upside down
res = YOLO(os.environ.get('OBJECT_MODEL', 'yolo26s.pt'))(frame, conf=conf, verbose=False)[0]
for b in sorted(res.boxes, key=lambda b: -float(b.conf)):
    x1, y1, x2, y2 = (float(v) for v in b.xyxy[0])
    print(f'{res.names[int(b.cls)]:14s} conf {float(b.conf):.2f}  box {int(x2 - x1)}x{int(y2 - y1)} px at ({int((x1 + x2) / 2)},{int((y1 + y2) / 2)})')
res.save('/tmp/see_bag.jpg')
print(f'{len(res.boxes)} boxes at conf >= {conf}; picture: /tmp/see_bag.jpg')
