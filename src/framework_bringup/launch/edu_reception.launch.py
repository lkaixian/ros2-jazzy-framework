"""RoboCup@Home Education 2025/26, Receptionist (speech; notes/EDU_PLAN.md): welcome two guests at the door, lead them to the living room, introduce each to the host
and the other guest (name and favourite drink), offer a free seat, and describe guest 1 to guest 2; gaze at the speaker and in the direction of travel.

  ros2 launch framework_bringup edu_reception.launch.py            # robot idle; add dry_run:=false when it may move
  say "start the task"                                             # the only thing that starts it
  ros2 launch ... start_spec:='{"goal":"edu reception task","steps":[{"macro":"hric_round","args":{"host":"John","living_place":"living_room"}}]}'   # the host's real name

Starts: audio (microphone, doorbell sound event, STT, TTS), the arm camera (OAK; with tools/start.sh the arm driver too), faces, objects (seats), person + pose + depth, Nav2, sensors, social extension. arm_extension runs (extensions.yaml live: false = it only plans and prints DRY:; this robot sets live: true in models/local.yaml) because the plan names ArmPoint and ArmPark and the validator refuses a plan whose nodes no running extension
advertises; the arm driver and live: true make it point. The door is open by default and the robot does not open it. Plan: macro hric_round (it says it is starting; per guest: go to receptionist_wait and wait for the door to open (lidar / a new person in view; a door that is open already: after 8 s a person within 2.5 m), welcome,
face them, ask name and drink, remember the look; show the drink at kitchen_drink (where it stands, which one from the left and beside which; no arm pointing; about 5 s to take it), ask the interest,
lead to livingroom_door, offer a seat (arm points, no driving), then introduce to the host; guest 2 is introduced to guest 1 with name and drink and
told how guest 1 looks; at the end the robot drives back to receptionist_wait).
Flow (macro hric_round; host, host_drink, host_pron are the facts announced before the test, passed in start_spec): at receptionist_wait it waits for the door to open (the lidar sees the cardboard door go) or, when the door is open already, for a person within 2.5 m after 8 s,
backs away until the face shows, asks "Hi, may I know what is your name?", says "Hi <name>, welcome!", asks the favourite drink and says it back, enrols the face, reads he / she and
the age from a vision-language model on the planner's llama-server (DescribeWithVLM; Gemma 4 E4B has an mmproj; the face model EstimateGender is the fallback), says "please follow me", checks by the lidar behind that the guest follows, then at livingroom_door it looks ONCE at the seats (no turning; a chair counts only when the lidar sees something within seat_max_m in its direction) and offers the free seat FIRST (it faces it and points with the arm from where it stands, ArmPoint at point_rate then ArmPark; it does not drive to the seat) and says which seat; then it looks at the host (the face enrolled under the host's name with the enroll_host macro, else the nearest person) and says "Hi <host>, this is <guest>, he/she likes to drink <drink>", "Hello everyone",
then tells the guest who the host is and what the host likes (a couch or bench: the free part beside whoever sits there is the seat). Guest 2 is also introduced to guest 1 and the other way round, and guest 1 is described to guest 2 (colours of top and bottoms, hair, glasses,
gender, age; at least the features nobody else shares).
Setup the day before / 2 h before: run macro enroll_host (the host in front of the camera) so the host has a fixed face and name.
GAPS: nothing looks at the speaker WHILE listening (only before each question); a wall behind the robot satisfies CheckBehind; seat finder = COCO chair/couch/bench boxes only (a coat or bag on a seat
is not seen; a host in the middle of a sofa leaves the ends only when the sofa is about three people wide); the gender/age model is a non-commercial research model with unmeasured accuracy on this camera
(it says they when unsure); no real microphone, doorbell or speaker test yet.
"""
from bt_common.launch_utils import task_launch


def generate_launch_description():
    return task_launch({
        'enable_audio': 'true',
        'announce_plans': 'false',
        'enable_sensors': 'true',
        'enable_navigation': 'true',
        'enable_object': 'true',
        'enable_person': 'true',
        'enable_pose': 'true',
        'enable_face': 'true',
        'enable_depth_ranging': 'true',
        'persons_topic': 'persons_ranged',
        'enable_odom': 'true',
        'enable_pid': 'true',
        'enable_nav': 'true',
        'enable_social': 'true',
        'enable_arm': 'true',
        'enable_oak': 'true',               # the arm camera: ArmLook tilts the arm up and the VLM describes the guest from its picture
        'mode_gate': 'true',             # refuse to start the plan while robot/mode is not run_ok (e-stop reader silent, stop latched): a silent latch looked like a stalled Nav2
        'max_runtime_sec': '1200',
        'start_phrase': 'start the task,start task',
        'start_spec': '{"goal":"edu reception task","steps":[{"macro":"hric_round","args":{}}]}',
    })
