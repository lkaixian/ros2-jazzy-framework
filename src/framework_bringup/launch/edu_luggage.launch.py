"""RoboCup@Home Education 2025/26, Carry My Luggage (navigation, 5 min, max 1050; notes/EDU_PLAN.md): take the bag the operator points at, follow the operator
outside to the luggage area through four obstacles (small object, hard-to-see object, crowd, retractable barriers), hand the bag back; bonus: re-enter, join the queue.

  ros2 launch framework_bringup edu_luggage.launch.py             # robot idle; add dry_run:=false when it may move
  say "ready"                                                     # the only thing that starts it (spoken, any time after the launch)
  ros2 launch ... start_spec:='{"goal":"edu luggage task","steps":[{"macro":"luggage_round","args":{"distance":"1.2"}}]}'   # other arguments

Starts: audio (microphone + STT + TTS), lidar + RealSense, Nav2, objects, person + pose + depth, odom/PID/nav/social extensions. No faces. arm_extension runs (extensions.yaml live: false = it only plans and prints DRY:) because the plan names arm nodes (OpenGripper, CloseGripper) and the validator refuses a plan whose
nodes no running extension advertises; the arm driver (`tools/arm/arm_up.sh`) and live: true are what make it move. While the start phrase is configured nothing the operator says becomes a task
(transcript_to_task_node); the spoken phrase publishes the task spec directly (no LLM) and the plan runs at once (auto_run; dry_run still keeps the hardware still).
Plan: macro luggage_round = say, optional bag handover (skipped when the arm or the handover fails), follow_until_told (stop words stop / we are here / we have
arrived / this is the car), give the bag back on "thank you", return_home (bonus, fails outside the map without ending the task).
Flow (macro luggage_round): "Which bag should I carry? Please point at it." -> PointedObject (the extended arm's line against backpack / handbag / suitcase boxes) -> "I will take the red backpack on my
left" (type from the detector, colour from the bag's crop) -> optional handover -> "I am ready. Say follow me" -> only the phrase "follow me" starts the follow (after 90 s it starts anyway) -> follow_until_told with
trail=true -> it stops only when the followed person says stop / we are here OR holds a hand up for a second AND stands still (WaitForStop in pose_extension): a stop from anyone else or while the operator walks is ignored.
The hand sign is five extended fingers on the raised hand (hand-landmark ONNX models in models/hand/, see docs/perception.md; a raised hand alone when the models are missing).
GAPS (notes/EDU_PLAN.md): the operator still hands the handle over (no grasp from the floor), nothing carries the bag in a safe pose while driving, depth obstacles are off (camera tilt unmeasured), nothing waits
for or asks a crowd to move, no queue. The way back is RetraceTrail (along the path the operator walked, odometry only, no map outside the arena) and then Nav2 to the start. None of it has run on the real base.
"""
import os

from bt_common.launch_utils import task_launch
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))      # symlink install: the launch file is in src/framework_bringup/launch


def _robot_processes():
    """What tools/start.sh starts besides the task: the e-stop node, the Kobuki driver (port by udev name) and the arm driver (tools/arm/arm_up.sh parks the arm on Ctrl+C, which
    can take 2 minutes: the launch sends SIGINT and waits 180 s before SIGTERM). base:=false / arm_driver:=false skip them; rviz:=true adds the views. The arm still only moves when live: true AND dry_run:=false."""
    estop = os.environ.get('ESTOP_PORT') or ('/dev/estop' if os.path.exists('/dev/estop') else
                                             '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0')
    kobuki_yaml = os.path.expanduser('~/ros2_ws/install/kobuki_node/share/kobuki_node/config/kobuki_node_params.yaml')
    base, arm, ui = (IfCondition(LaunchConfiguration(k)) for k in ('base', 'arm_driver', 'rviz'))
    return [
        DeclareLaunchArgument('base', default_value='true', description='false: do not start the e-stop node and the Kobuki driver (already running)'),
        DeclareLaunchArgument('arm_driver', default_value='true', description='false: do not start tools/arm/arm_up.sh (already running, or no arm)'),
        DeclareLaunchArgument('rviz', default_value='false', description='true: also open rviz2 (tools/rviz/edu_view.rviz) and the follow view (who the robot follows, boxed green) in rqt_image_view'),
        ExecuteProcess(cmd=['python3', os.path.join(REPO, 'tools', 'estop', 'estop_node.py'), '--port', estop], cwd=REPO, output='screen', condition=base, name='estop'),
        ExecuteProcess(cmd=['ros2', 'run', 'kobuki_node', 'kobuki_ros_node', '--ros-args', '--params-file', kobuki_yaml,
                            '-p', f"device_port:={os.environ.get('KOBUKI_PORT', '/dev/kobuki')}"], output='screen', condition=base, name='kobuki'),
        ExecuteProcess(cmd=[os.path.join(REPO, 'tools', 'arm', 'arm_up.sh')], output='screen', condition=arm, name='arm_up', sigterm_timeout='180', sigkill_timeout='60'),
        ExecuteProcess(cmd=['rviz2', '-d', os.path.join(REPO, 'tools', 'rviz', 'edu_view.rviz')], output='screen', condition=ui, name='rviz'),
        ExecuteProcess(cmd=['python3', os.path.join(REPO, 'tools', 'follow_view.py')], output='screen', condition=ui, name='followview'),
        ExecuteProcess(cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/follow/view'], output='screen', condition=ui, name='followrqt'),
    ]


def generate_launch_description():
    # the bag detector (classes paper_bag, handle) for the detector nodes this launch starts, the same as tools/start.sh; an exported OBJECT_MODEL / OBJECT_CONF wins
    bag = os.path.join(REPO, 'models', 'paperbag.pt')
    if os.path.isfile(bag):
        os.environ.setdefault('OBJECT_MODEL', bag)
    os.environ.setdefault('OBJECT_CONF', '0.25')
    return task_launch({
        'enable_audio': 'true',
        'announce_plans': 'false',
        'enable_sensors': 'true',
        'enable_navigation': 'true',
        'image_topic': '/camera/camera/color/image_raw',      # the detectors read the RealSense colour image (empty = they open a webcam, as safety_check.launch.py avoids the same way)
        'enable_object': 'true',
        'enable_person': 'true',
        'enable_pose': 'true',
        'enable_face': 'false',
        'enable_depth_ranging': 'true',
        'enable_odom': 'true',
        'enable_pid': 'true',
        'enable_nav': 'true',
        'enable_social': 'true',
        'enable_board_guard': 'true',      # a yellow board in the RealSense picture stops all motion until it is taken away (new rule)
        'enable_arm': 'true',
        'enable_oak': 'false',
        'persons_topic': 'persons_ranged',
        'mode_gate': 'true',             # refuse to start the plan while robot/mode is not run_ok (a latched e-stop shows at once)
        'max_runtime_sec': '1200',
        'start_phrase': 'ready',
        'start_spec': '{"goal":"edu luggage task","steps":[{"macro":"luggage_round","args":{}}]}',
    }, extra=_robot_processes())
