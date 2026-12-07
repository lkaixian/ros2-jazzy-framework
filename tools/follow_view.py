#!/usr/bin/env python3
"""Who is the robot following?  Publishes /follow/view: the colour camera with every person boxed and the FOLLOWED one in thick green ("FOLLOWING id N").
Open it next to rviz:   ros2 run rqt_image_view rqt_image_view /follow/view      (tools/start.sh --rviz starts this node and rqt for you)
The followed id is /follow/operator (FollowTarget with lock=true, set when it picks the person); before "follow me" nobody is boxed green."""
import cv2
import rclpy
from person_detection_msgr.msg import PersonArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32
from yolo11_common.base_node import bgr_to_image, image_to_bgr


class FollowView(Node):
    def __init__(self):
        super().__init__('follow_view')
        self.persons, self.operator = None, -1
        self.pub = self.create_publisher(Image, 'follow/view', 1)
        self.create_subscription(PersonArray, 'persons', lambda m: setattr(self, 'persons', m), 10)
        self.create_subscription(Int32, 'follow/operator', lambda m: setattr(self, 'operator', m.data),
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.draw, qos_profile_sensor_data)

    def draw(self, msg):
        frame, pm = image_to_bgr(msg), self.persons
        if pm is not None and pm.image_width:
            sx, sy = frame.shape[1] / pm.image_width, frame.shape[0] / pm.image_height
            for p in pm.persons:
                mine = p.track_id == self.operator and self.operator >= 0
                a, b = (int(p.x_min * sx), int(p.y_min * sy)), (int(p.x_max * sx), int(p.y_max * sy))
                cv2.rectangle(frame, a, b, (0, 220, 0) if mine else (200, 200, 200), 6 if mine else 1)
                cv2.putText(frame, f'FOLLOWING id {p.track_id}' if mine else f'id {p.track_id}', (a[0], max(18, a[1] - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9 if mine else 0.5, (0, 220, 0) if mine else (200, 200, 200), 2)
        self.pub.publish(bgr_to_image(frame, msg.header))


def main():
    rclpy.init()
    rclpy.spin(FollowView())


if __name__ == '__main__':
    main()
