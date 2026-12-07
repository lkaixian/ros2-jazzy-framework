"""Safety check round: base + e-stop + sensors + detectors + person guard + Nav2 on the receptionist map + rviz2 + teleop. No plan or task runs.

  ros2 launch framework_bringup safety_check.launch.py                          # map ~/maps/receptionist.yaml; a teleop window opens (w/a/s/d)
  ros2 launch framework_bringup safety_check.launch.py initial_pose:=0.56,-2.63,1.52   # x,y,yaw where the robot stands (else rviz "2D Pose Estimate")
In rviz2 (tools/rviz/edu_view.rviz: map, costmaps, scan, camera images): set the pose, then "Nav2 Goal" and click the destination. THIS DRIVES THE REAL ROBOT
(Nav2 -> cmd_vel_mux -> Kobuki; dry_run belongs to the plan executor, which is not running). Max 0.3 m/s from the mux; a person at the hardware e-stop.

What to check (a person at the hardware e-stop, wheels clear or a slow speed):
  1. e-stop: press it while driving: the robot stops at once and `ros2 topic echo safety/stop_state` says latched; release it, then reset.
  2. a person stepping into the path closer than person_guard_node.stop_m (1.2 m, centre of the picture) allows no forward motion: the log says
     'person in the path'; backing and turning still work; it clears when they leave. Needs the depth camera (distance_m): a person without a depth reading is ignored.
The Kobuki cliff latch and the depth terrain check (step/hole/slope) are OFF here (flat arena confirmed by the organisers): the robot will drive
off an edge or down a step. Bumpers, e-stop and the person guard stay on. enable_cliff:=true / enable_terrain:=true is a task-launch default only.
Starts: /dev/estop reader (python3 tools/estop/estop_node.py; run only ONE: enable_estop:=false if another is already running), the Kobuki driver
(/dev/kobuki), RPLIDAR + RealSense (sensors.launch.py), YOLO object + person detection on the RealSense colour image with depth ranging,
the cmd_vel mux with person_guard_node, and the keyboard teleop. Same speed clamps and watchdog as every task; the software mux is not an e-stop.
shortcut: the guard sees only what the RealSense sees (about 69 degrees ahead, 0.4 m to a few metres): a person at the side or behind is not seen.
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

REPO = os.environ.get('FRAMEWORK_REPO', os.path.expanduser('~/ros2-jazzy-framework'))
KOBUKI = os.path.expanduser('~/ros2_ws/install/kobuki_node/share/kobuki_node/config/kobuki_node_params.yaml')
RS_COLOUR = '/camera/camera/color/image_raw'


def include(name, **args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('framework_bringup'), 'launch', name)),
                                    launch_arguments={k: str(v) for k, v in args.items()}.items())


def _navigation(context):
    args = {'map': LC('map').perform(context)}
    if LC('initial_pose').perform(context):
        args['initial_pose'] = LC('initial_pose').perform(context)
    if not os.path.isfile(args['map']):
        raise FileNotFoundError(f"map {args['map']} not found (map:=/path/to/map.yaml)")
    return [include('navigation.launch.py', **args)]


def generate_launch_description():
    estop_port = '/dev/estop' if os.path.exists('/dev/estop') else \
        '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
    return LaunchDescription([
        DeclareLaunchArgument('enable_estop', default_value='true'),
        DeclareLaunchArgument('enable_teleop', default_value='true'),
        DeclareLaunchArgument('estop_port', default_value=estop_port),
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/maps/receptionist.yaml')),
        DeclareLaunchArgument('initial_pose', default_value=''),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('kobuki_port', default_value='/dev/kobuki'),
        # fail-closed reader: if it dies the mux stays stopped
        ExecuteProcess(cmd=['python3', os.path.join(REPO, 'tools/estop/estop_node.py'), '--port', LC('estop_port')],
                       name='estop', output='screen', condition=IfCondition(LC('enable_estop'))),
        # the stock launch file opens /dev/ttyUSB0, which is the RPLIDAR here: name the port
        Node(package='kobuki_node', executable='kobuki_ros_node', output='screen',
             parameters=[KOBUKI, {'device_port': LC('kobuki_port')}]),
        include('sensors.launch.py', enable_camera='true'),
        include('perception.launch.py', image_topic=RS_COLOUR, enable_object='true', enable_person='true', enable_face='false',
                enable_depth_ranging='true'),
        include('extensions.launch.py', enable_odom='false', enable_pid='false', enable_pose='false', enable_social='false',
                enable_nav='false', enable_arm='false', enable_person_guard='true',
                enable_cliff='false', enable_terrain='false',     # the arena is flat (organisers confirmed)
                cmd_vel_topic='commands/velocity'),
        OpaqueFunction(function=_navigation),
        ExecuteProcess(cmd=['rviz2', '-d', os.path.join(REPO, 'tools/rviz/edu_view.rviz')], name='rviz', output='screen',
                       condition=IfCondition(LC('enable_rviz'))),
        # teleop reads the keyboard, so it needs its own terminal window
        ExecuteProcess(cmd=['gnome-terminal', '--', 'ros2', 'run', 'framework_bringup', 'teleop'], name='teleop',
                       condition=IfCondition(LC('enable_teleop'))),
    ])
