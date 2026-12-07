"""Navigation sensors: RPLIDAR A1 (sllidar_ros2 from ~/ros2_ws) and Intel RealSense (+ optional
depth -> 2D scan). Opens real devices: only run it on the robot.

  ros2 launch framework_bringup sensors.launch.py                 # lidar + camera
  ros2 launch framework_bringup sensors.launch.py enable_camera:=false lidar_port:=/dev/ttyUSB1
  ros2 launch framework_bringup sensors.launch.py depth_scan:=true # /depth_scan for the costmaps

  ros2 launch framework_bringup sensors.launch.py enable_oak:=true  # + the arm camera (Luxonis OAK)

Parameters: param/navigation.yaml (lidar:, depth_scan:), param/realsense.yaml (rs_launch args), param/oak.yaml (depthai args).
The Kobuki base driver is not started here:  ros2 launch kobuki_node kobuki_node-launch.py
(it publishes TF odom -> base and listens on commands/velocity).
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from ament_index_python.packages import PackageNotFoundError
from bt_common.launch_utils import (declare_overrides, declare_params_dir, flag, given,
                                    load_yaml, param_path)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _lidar(context, cfg):
    lc = cfg['lidar']
    try:
        share(lc['launch_package'])      # only checks that the package is installed
    except PackageNotFoundError:
        return [LogInfo(msg=f"[sensors] package {lc['launch_package']} not found: lidar NOT "
                            f'started (build ~/ros2_ws and source it first)')]
    # The vendor launch file is the same single sllidar_node with these parameters (scan_mode is not passed there either), but it cannot be
    # restarted: when the driver exits (USB hiccup, failed health check at start) /scan stays dead and AMCL never localises. So start the node here, respawned.
    args = {'serial_port': lc['serial_port'], 'frame_id': lc['frame_id']}
    for arg, key in (('lidar_port', 'serial_port'), ('lidar_frame', 'frame_id')):
        v = given(context, arg)
        if v is not None:
            args[key] = v
    return [Node(package=lc['launch_package'], executable='sllidar_node', name='sllidar_node', output='screen', respawn=True, respawn_delay=2.0,
                 parameters=[{'channel_type': 'serial', 'serial_port': args['serial_port'], 'serial_baudrate': int(lc['serial_baudrate']),
                              'frame_id': args['frame_id'], 'inverted': False, 'angle_compensate': str(lc['angle_compensate']).lower() == 'true'}])]


def _camera(context):
    try:
        pkg = share('realsense2_camera')
    except PackageNotFoundError:
        return [LogInfo(msg='[sensors] realsense2_camera not installed: camera NOT started')]
    rs = load_yaml(param_path(context, 'realsense.yaml'))
    args = {k: (str(v).lower() if isinstance(v, bool) else str(v)) for k, v in rs.items()}
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'rs_launch.py')),
        launch_arguments=args.items())]


def _oak(context):
    try:
        pkg = share('depthai_ros_driver')
    except PackageNotFoundError:
        return [LogInfo(msg='[sensors] depthai_ros_driver not installed (sudo apt install ros-jazzy-depthai-ros-driver): OAK NOT started')]
    args = {k: (str(v).lower() if isinstance(v, bool) else str(v)) for k, v in load_yaml(param_path(context, 'oak.yaml')).items()}
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'camera.launch.py')),
        launch_arguments=args.items())]


def _depth_scan(context, cfg):
    rs = load_yaml(param_path(context, 'realsense.yaml'))
    cam = f"/{rs.get('camera_namespace', 'camera')}/{rs.get('camera_name', 'camera')}"
    return [Node(package='depthimage_to_laserscan', executable='depthimage_to_laserscan_node',
                 name='depthimage_to_laserscan', output='screen',
                 parameters=[dict(cfg['depth_scan'])],
                 remappings=[('depth', f'{cam}/depth/image_rect_raw'),
                             ('depth_camera_info', f'{cam}/depth/camera_info'),
                             ('scan', '/depth_scan')])]


def _depth_as_scan(context, cfg):
    """/scan from the front depth camera (87 degrees, 0.3-8 m, level at the lens height) instead of the 360 degree lidar. shortcut: a narrow view, blind to the sides,
    behind and below the lens: localisation is weaker, backing up and turning in place are blind. Upgrade: a working lidar."""
    rs = load_yaml(param_path(context, 'realsense.yaml'))
    cam = f"/{rs.get('camera_namespace', 'camera')}/{rs.get('camera_name', 'camera')}"
    return [LogInfo(msg='[sensors] DEPTH_LIDAR=1: /scan comes from the RealSense depth image (front 87 degrees only), the lidar is NOT started'),
            Node(package='depthimage_to_laserscan', executable='depthimage_to_laserscan_node', name='depthimage_to_laserscan', output='screen',
                 parameters=[{'scan_height': 40, 'range_min': 0.3, 'range_max': 8.0, 'output_frame': cfg['depth_scan']['output_frame']}],
                 remappings=[('depth', f'{cam}/depth/image_rect_raw'), ('depth_camera_info', f'{cam}/depth/camera_info'), ('scan', '/scan')])]


def _actions(context):
    cfg = load_yaml(param_path(context, 'navigation.yaml'))
    out = []
    if os.environ.get('DEPTH_LIDAR') == '1':     # TEMPORARY (lidar dead): the RealSense depth image stands in for the lidar on /scan; tools/start.sh --depth-lidar sets this
        out += _depth_as_scan(context, cfg)
    elif flag(context, 'enable_lidar'):
        out += _lidar(context, cfg)
    if flag(context, 'enable_camera'):
        out += _camera(context)
    if flag(context, 'enable_oak'):
        out += _oak(context)
    if flag(context, 'depth_scan') and os.environ.get('DEPTH_LIDAR') != '1':      # (DEPTH_LIDAR=1 already publishes the same image as /scan)
        out += _depth_scan(context, cfg)
    return out


def generate_launch_description():
    return LaunchDescription([
        declare_params_dir(),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('enable_camera', default_value='true'),
        DeclareLaunchArgument('enable_oak', default_value='false',
                              description='the arm camera (Luxonis OAK-D-LITE, param/oak.yaml)'),
        DeclareLaunchArgument('depth_scan', default_value='true',
                              description='publish /depth_scan from the RealSense depth image: the second (2.5D) obstacle source RetraceTrail uses next to the lidar'),
        *declare_overrides('lidar_port', 'lidar_frame'),
        OpaqueFunction(function=_actions),
    ])
