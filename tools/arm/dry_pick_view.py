#!/usr/bin/env python3
"""Two camera windows (OAK on the gripper, RealSense) and a DRY PickObject on key G. Q / Esc quits.
   python3 tools/arm/dry_pick_view.py [--label handle] [--pitch 10] [--action arm_extension/execute]
Needs arm_eye.sh (/arm_eye/image), the RealSense driver and arm_extension_node. G sends one PickObject goal and prints the result.
Safety: it refuses to send when arm_extension_node has live: true (the arm would really move); fix the param, do not bypass it here."""
import argparse

import cv2
import rclpy
from bt_pipeline_msgs.action import ExecuteNode
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import Image
from yolo11_common.base_node import image_to_bgr

a = argparse.ArgumentParser()
a.add_argument('--label', default='handle')
a.add_argument('--pitch', default='10')
a.add_argument('--action', default='arm_extension/execute')
a.add_argument('--oak', default='/arm_eye/image')
a.add_argument('--realsense', default='/camera/camera/color/image_raw')
args = a.parse_args()

rclpy.init()
n = Node('dry_pick_view')
frames = {'OAK (gripper)': None, 'RealSense (base)': None}
for title, topic in (('OAK (gripper)', args.oak), ('RealSense (base)', args.realsense)):
    n.create_subscription(Image, topic, lambda m, t=title: frames.__setitem__(t, image_to_bgr(m)), Q)
ac = ActionClient(n, ExecuteNode, args.action)
state = {'goal': None, 'msg': 'press G: dry pick'}


def live_is_true():
    """True / False from the arm extension's `live` parameter; None when it cannot be read."""
    for name, ns in n.get_node_names_and_namespaces():
        if 'arm_extension' in name and 'health' not in name:
            cli = n.create_client(GetParameters, f"{ns.rstrip('/')}/{name}/get_parameters")
            if not cli.wait_for_service(timeout_sec=2.0):
                return None
            f = cli.call_async(GetParameters.Request(names=['live']))
            rclpy.spin_until_future_complete(n, f, timeout_sec=3.0)
            return bool(f.result().values[0].bool_value) if f.done() and f.result().values else None
    return None


def send():
    live = live_is_true()
    if live is not False:
        state['msg'] = 'NOT SENT: arm_extension live is %s (must be false for a dry pick)' % ('TRUE' if live else 'unreadable')
        return
    if not ac.wait_for_server(timeout_sec=2.0):
        state['msg'] = f'NOT SENT: no action server {args.action}'
        return
    goal = ExecuteNode.Goal(node_id='PickObject', port_names=['label', 'pitch_deg'], port_values=[args.label, args.pitch])
    f = ac.send_goal_async(goal)
    f.add_done_callback(lambda ff: state.update(goal=ff.result().get_result_async()) if ff.result().accepted else state.update(msg='goal refused'))
    state['msg'] = 'dry pick sent...'


try:
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.03)
        for title, img in frames.items():
            if img is not None:
                img = img.copy()
                cv2.putText(img, state['msg'], (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow(title, img)
        g = state['goal']
        if g is not None and g.done():
            r = g.result().result
            state.update(goal=None, msg=f"{'OK' if r.success else 'FAILED'}: {r.message}"[:200])
            print(state['msg'], flush=True)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord('g'), ord('G')) and state['goal'] is None:
            send()
            print(state['msg'], flush=True)
        if k in (ord('q'), 27):
            break
finally:
    cv2.destroyAllWindows()
    rclpy.shutdown()
