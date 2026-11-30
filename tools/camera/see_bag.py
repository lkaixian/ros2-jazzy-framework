#!/usr/bin/env python3
"""What does the detector call the bag?  Hold the bag where the robot will see it, then (camera running: the task, or `ros2 launch framework_bringup sensors.launch.py enable_lidar:=false`):
    python3 tools/camera/see_bag.py [conf=0.05]
Takes one RealSense colour frame, runs yolo26s on it with a LOW confidence and prints EVERY box (label, confidence, size, distance from the image centre),
and saves the annotated picture to /tmp/see_bag.jpg. The task needs the bag as handbag / backpack / suitcase at conf >= 0.4 (param/perception.yaml)."""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from yolo11_common.base_node import image_to_bgr

conf = float(sys.argv[1]) if len(sys.argv) > 1 else 0.05
rclpy.init()
n, got = Node('see_bag'), []
n.create_subscription(Image, '/camera/camera/color/image_raw', got.append, qos_profile_sensor_data)
t = time.time()
while not got and time.time() - t < 15:
    rclpy.spin_once(n, timeout_sec=0.2)
if not got:
    sys.exit('no picture on /camera/camera/color/image_raw: is the RealSense running?')
from ultralytics import YOLO      # noqa: E402
frame = image_to_bgr(got[-1])
res = YOLO('yolo26s.pt')(frame, conf=conf, verbose=False)[0]
for b in sorted(res.boxes, key=lambda b: -float(b.conf)):
    x1, y1, x2, y2 = (float(v) for v in b.xyxy[0])
    print(f'{res.names[int(b.cls)]:14s} conf {float(b.conf):.2f}  box {int(x2 - x1)}x{int(y2 - y1)} px at ({int((x1 + x2) / 2)},{int((y1 + y2) / 2)})')
res.save('/tmp/see_bag.jpg')
print(f'{len(res.boxes)} boxes at conf >= {conf}; picture: /tmp/see_bag.jpg')
