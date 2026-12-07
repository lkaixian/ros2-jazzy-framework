"""Stage II Restaurant (minutes 5.3): new location outside the arena (maybe a real restaurant), two customers, receive and handle both orders.

Starts: speech (no LLM), people + pose + depth (customer calls the robot), objects, lidar + RealSense, Nav2. The arm (arm_extension; live: false until set in param/extensions.yaml, target_source base_camera = the RealSense) picks the order's items at the bar and puts them on the table.
Map: built live (slam:=slam_toolbox, 2D lidar; the 2024/25 rules disqualify mapping the place in advance). The robot remembers its start pose = the Kitchen-bar (RememberPose)
and returns to it by pose, since a fresh map knows no place names.
Seeing: the RealSense feeds the object detector (chair, dining table, tv ...), the person detector + pose (waving) and depth ranging (distance_m); see_customer says where the
customer is from those objects. Detection does not give the table's surface height or pose, so the arm's put-down point stays the taught 'table' place.
Plan: say "start the task" (or tools/go.sh) -> the fixed spec runs macro restaurant_round: the start pose is the bar (RememberPose; the robot talks to whoever stands there, no barman face), then up to 20 times, per customer:
find_waving_person (turns right slowly in three 60 degree steps, 180 degrees at most, for a raised hand), approach_person, ArmLook + EnrollFace source=arm (the arm camera on the customer's face, remembered),
RememberPose (the table), take_order (asks, "Is there anything else?" until a no, repeats the order back, needs a yes, asking again until it is confirmed; the order stays free text: the menu is unknown, no ExtractOrder), back to the bar,
tell_order (speaks it for the barman), serve_order_tray (asks the barman to put it on the tray and say "order ready", reminds every 10 s up to 18 times, drives to the customer, turns to the remembered face, says the
order and asks for "done"; done is also WaitForPickup = the customer leaves the view and comes back), then back to the bar for the next customer. serve_order (PickObject / PlaceObject) stays a macro, not used here.
Score sheet (15 min): wave 2x100, reach table 2x100, order 2x300, serve 2x300, social 50, tray bonus 2x200; penalties: no eye contact when ordering 2x-100, guided 2x-200,
barman hands objects to the robot 4x-50, guest takes from tray/hand 4x-50, told where a table is 2x-100. Macros validated, never run on a robot.
GAPS: the menu in vocab.yaml is a placeholder and COCO labels only (several drinks are 'bottle'); the arm picks one object per trip, carries it with the arm out, and the 'table' arm place is a taught
placeholder (the customers' tables differ in height); one object per trip is slow (a live pick took ~110 s dry): 15 minutes is tight; no eye-contact turn (the RealSense is fixed); customers handled one at a time (no simultaneous calls, no queue); SLAM drift in a big or glassy room; waving relies on the T-13 geometry;
depth obstacles off until the camera TF is measured. Never run on a robot.
Any enable_* below can be overridden on the command line; dry_run stays true until you pass dry_run:=false. Notes: docs/robocup-tasks.md.
"""
from bt_common.launch_utils import task_launch


def generate_launch_description():
    return task_launch({
        'enable_audio': 'true',
        'enable_sensors': 'true',
        'enable_navigation': 'true',
        'enable_object': 'true',
        'enable_person': 'true',
        'enable_pose': 'true',
        'enable_face': 'true',            # the barman's and each customer's face are remembered (EnrollFace) and found again (FindPerson)
        'enable_depth_ranging': 'true',
        'enable_odom': 'true',
        'enable_pid': 'true',
        'enable_nav': 'true',
        'enable_social': 'true',
        'enable_arm': 'true',
        'enable_oak': 'true',             # the arm camera: ArmLook tilts the arm up and keeps the customer's face in view
        'persons_topic': 'persons_ranged',
        # the rules disqualify mapping the place in advance (4.3): build the map live while navigating (2D lidar SLAM; slam:=rtabmap for RGB-D 3D)
        'slam': 'slam_toolbox',
        # a fixed task: the spoken start signal submits the plan, so no LLM (no llm_bridge, no llama-server/Gemma) and customers' speech never becomes a task
        'enable_llm': 'false',
        'start_llama_server': 'false',
        'announce_plans': 'false',
        'start_phrase': 'start the task,start task',
        'start_spec': '{"goal":"restaurant","steps":[{"macro":"restaurant_round"}]}',
        'mode_gate': 'true',             # refuse to start the plan while robot/mode is not run_ok (a latched e-stop shows at once)
        'max_runtime_sec': '1200'})
