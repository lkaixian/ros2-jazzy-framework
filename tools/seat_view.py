#!/usr/bin/env python3
"""Which seats are free?  Publishes /seats/view: the colour camera with every chair / couch / bench boxed, GREEN = free (the place the robot would send a guest to,
widest first: "1"), RED = occupied, plus a count. Same rule as FindFreeSeat (pose_extension.people.free_spots) on /objects and /persons.
    ros2 run rqt_image_view rqt_image_view /seats/view          (tools/start.sh edu_reception --rviz starts this node and rqt for you)
When the picture shows no seats at all, /objects is not publishing (the detector stalled): the footer says how old the last detections are."""
import time

import cv2
import rclpy
from object_detection_msgr.msg import ObjectArray
from person_detection_msgr.msg import PersonArray
from pose_extension.people import free_spots
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from yolo11_common.base_node import bgr_to_image, image_to_bgr

SEATS = ('chair', 'couch', 'bench')


class SeatView(Node):
    def __init__(self):
        super().__init__('seat_view')
        self.objs = self.pers = None
        self.t_obj = self.t_per = 0.0
        self.pub = self.create_publisher(Image, 'seats/view', 1)
        self.create_subscription(ObjectArray, 'objects', lambda m: (setattr(self, 'objs', m), setattr(self, 't_obj', time.monotonic())), qos_profile_sensor_data)
        self.create_subscription(PersonArray, 'persons', lambda m: (setattr(self, 'pers', m), setattr(self, 't_per', time.monotonic())), 10)
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.draw, qos_profile_sensor_data)

    def draw(self, msg):
        frame, now = image_to_bgr(msg), time.monotonic()
        o, p = self.objs, self.pers
        age = now - self.t_obj if o is not None else None
        free = 0
        if o is not None and o.image_width:
            sx, sy = frame.shape[1] / o.image_width, frame.shape[0] / o.image_height
            seats = [(x.label, (x.x_min, x.y_min, x.x_max, x.y_max), x.confidence) for x in o.objects if x.label in SEATS]
            psx, psy = (frame.shape[1] / p.image_width, frame.shape[0] / p.image_height) if p is not None and p.image_width else (1, 1)
            people = [((q.x_min * psx) / sx, (q.y_min * psy) / sy, (q.x_max * psx) / sx, (q.y_max * psy) / sy) for q in (p.persons if p is not None else [])]
            spots = free_spots(seats, people)
            free = len(spots)
            has_free = {tuple(sp[4]) for sp in spots}
            for label, box, conf in seats:
                if tuple(box) in has_free:      # a free place on it: drawn green below (a couch with a free end keeps its green slot)
                    continue
                x1, y1, x2, y2 = (int(box[0] * sx), int(box[1] * sy), int(box[2] * sx), int(box[3] * sy))
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 220), 2)
                cv2.putText(frame, f'{label} OCCUPIED {conf:.2f}', (x1, max(18, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 220), 2)
            for k, (label, cx, w, shared, box) in enumerate(spots, 1):
                x1, x2, y1, y2 = int((cx - w / 2) * sx), int((cx + w / 2) * sx), int(box[1] * sy), int(box[3] * sy)
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 4)
                cv2.putText(frame, f'{k}: FREE {label}', (x1, min(frame.shape[0] - 8, y2 + 22)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 0), 2)
        foot = f'free seats: {free}' if age is not None and age < 1.0 else ('NO RECENT OBJECT DETECTIONS' + (f' (last {age:.1f} s ago)' if age is not None else ' (none yet)'))
        cv2.putText(frame, foot, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255) if age is not None and age < 1.0 else (0, 165, 255), 3)
        self.pub.publish(bgr_to_image(frame, msg.header))


def main():
    rclpy.init()
    rclpy.spin(SeatView())


if __name__ == '__main__':
    main()
