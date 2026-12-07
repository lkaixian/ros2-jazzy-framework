#!/usr/bin/env bash
# One command instead of many terminals. It never turns on real motion by itself.
#   tools/start.sh base                    e-stop reader + Kobuki driver
#   tools/start.sh arm [--oak]             RealSense + object detector + arm extension (+ the OAK eye with --oak)
#                                          the arm DRIVER is not in here: run tools/arm/arm_up.sh in its own terminal first (Ctrl+C there parks the arm)
#   tools/start.sh task NAME [--move]      base + one task launch; NAME = gpsr egpsr inspection receptionist restaurant help_me_carry edu_luggage edu_reception
#                                          storing_groceries clean_the_table give_me_a_hand robocup
#   tools/start.sh stop                    stop everything this project started (tools/stop_all.sh)
#   edu_reception needs the map and the host facts announced before the test (given on the command line, checked before anything starts):
#     tools/start.sh task edu_reception --move --rviz --map ~/maps/roomtest_clean.yaml --pose 0.56,-2.63,1.52 --host David --drink coke --pron he --interest photography
#   --map FILE (a Nav2 map yaml; required) --pose x,y,yaw (initial pose) --host NAME --drink DRINK --pron he|she|they --interest INTEREST (the host's, one of the 8 fixed ones; default none); any other `name:=value` goes to the launch as it is.
# --rviz on any of them also opens rviz2 with the map, costmaps, lidar scan and every camera image (tools/rviz/edu_view.rviz).
# --list on any of them prints the commands and starts nothing.
# --move runs the task with dry_run:=false (the base and the extensions WILL command hardware) and asks you to type go. The arm's own switch is
# separate: `live` in src/framework_bringup/param/extensions.yaml (false = it only plans and prints DRY:).
# Output goes to /tmp/robot_start/<name>.log and to this terminal with a prefix; Ctrl+C stops everything this script started.
set -u
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/.." && pwd)
mode=${1:-}
[ $# -gt 0 ] && shift
task=""
if [ "$mode" = task ]; then task=${1:-}; [ $# -gt 0 ] && shift; fi
LIST="" MOVE="" OAK="" RVIZ="" DEPTHLIDAR="" MAP="" POSE="" HOST="" DRINK="" PRON="he" INTEREST="none" PASS=()
while [ $# -gt 0 ]; do
  case $1 in
    --list) LIST=1 ;; --move) MOVE=1 ;; --depth-lidar) DEPTHLIDAR=1 ;; --oak) OAK=1 ;; --rviz) RVIZ=1 ;;
    --map|--pose|--host|--drink|--pron|--interest)
      [ $# -ge 2 ] || { echo "$1 needs a value" >&2; exit 2; }
      case $1 in --map) MAP=$2 ;; --pose) POSE=$2 ;; --host) HOST=$2 ;; --drink) DRINK=$2 ;; --pron) PRON=$2 ;; --interest) INTEREST=$2 ;; esac
      shift ;;
    *:=*) PASS+=("$1") ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done
TASKS="gpsr egpsr inspection receptionist restaurant help_me_carry storing_groceries clean_the_table give_me_a_hand robocup edu_luggage edu_reception"
ARM_TASKS="egpsr storing_groceries clean_the_table give_me_a_hand robocup"
ARM_DRIVER_TASKS="edu_reception edu_luggage restaurant"        # these start the arm driver too (arm_up.sh): the arm is part of the task, not a second terminal

if [ "$mode" = stop ]; then exec "$here/stop_all.sh"; fi

# two readers on /dev/estop fight over the serial port: the button flaps (E-STOP PRESSED / reset every 50 ms) and the mux keeps latching, so the robot never moves
if { [ "$mode" = base ] || [ "$mode" = task ]; } && [ -z "$LIST" ] && pgrep -f 'tools/estop/estop_node.py' >/dev/null; then
  echo "an e-stop reader is already running ($(pgrep -f 'tools/estop/estop_node.py' | tr '\n' ' ')): a second one would fight it over /dev/estop." >&2
  echo "run tools/start.sh stop first (or Ctrl+C the terminal that started it)." >&2
  exit 1
fi

# a lidar that does not answer shows up minutes later as "operation time out" and a robot that cannot localise: ask it now (LIDAR_CHECK=0 skips)
if [ -n "$DEPTHLIDAR" ]; then   # TEMPORARY: lidar dead, the front depth camera is /scan (narrow view: spotter beside the robot, slow)
  export DEPTH_LIDAR=1
  echo "DEPTH_LIDAR=1: no lidar; /scan comes from the RealSense depth image (front 87 degrees). Weaker localisation, blind sides and back." >&2
fi
if [ "$mode" = task ] && [ -n "$MOVE" ] && [ -z "$LIST" ] && [ -z "$DEPTHLIDAR" ] && [ "${LIDAR_CHECK:-1}" != 0 ]; then
  python3 "$here/lidar_check.py" >/tmp/robot_start_lidar_check.txt 2>&1 || { cat /tmp/robot_start_lidar_check.txt >&2; echo "the lidar check failed (LIDAR_CHECK=0 starts anyway)." >&2; exit 1; }
fi

case $task in edu_luggage|help_me_carry) export OBJECT_CONF=${OBJECT_CONF:-0.25}; [ -f "$repo/models/paperbag.pt" ] && export OBJECT_MODEL=${OBJECT_MODEL:-$repo/models/paperbag.pt} ;; esac     # the detector calls a black paper bag 'laptop' 0.32 / 'suitcase' 0.12: the default 0.4 never reports it (the bag labels are in luggage_round)

estop_port() {
  if [ -n "${ESTOP_PORT:-}" ]; then echo "$ESTOP_PORT"
  elif [ -e /dev/estop ]; then echo /dev/estop
  else echo /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0; fi
}

# what the task launch gets besides dry_run: the map, the start pose, the host facts (as the spec the START phrase runs), anything given as name:=value
LAUNCH_ARGS=""
if [ "$mode" = task ]; then
  if [ -n "$MAP" ]; then
    MAP=${MAP/#\~/$HOME}
    [ -f "$MAP" ] || { echo "--map: no such file: $MAP" >&2; exit 2; }
    LAUNCH_ARGS+=" map:=$MAP"
  fi
  if [ -n "$POSE" ]; then
    [[ $POSE =~ ^-?[0-9.]+,-?[0-9.]+,-?[0-9.]+$ ]] || { echo "--pose: x,y,yaw numbers, e.g. 0.56,-2.63,1.52" >&2; exit 2; }
    LAUNCH_ARGS+=" initial_pose:=$POSE"
  fi
  if [ "$task" = edu_reception ]; then
    [ -n "$MAP" ] || { echo "edu_reception needs --map FILE (the Nav2 map yaml of the arena, e.g. ~/maps/roomtest_clean.yaml)" >&2; exit 2; }
    [ -n "$HOST" ] && [ -n "$DRINK" ] || { echo "edu_reception needs --host NAME and --drink DRINK (announced 2 h before the test)" >&2; exit 2; }
    [[ $HOST =~ ^[A-Za-z][A-Za-z\ -]{0,30}$ && $DRINK =~ ^[A-Za-z][A-Za-z\ -]{0,30}$ ]] || { echo "--host / --drink: letters, spaces and - only" >&2; exit 2; }
    case $PRON in he|she|they) ;; *) echo "--pron: he, she or they" >&2; exit 2 ;; esac
    case $INTEREST in none|gardening|"science fiction"|cooking|hiking|photography|"classical music"|"board games"|football) ;; *) echo "--interest: one of the 8 fixed interests (or leave it out)" >&2; exit 2 ;; esac
    LAUNCH_ARGS+=" start_spec:='{\"goal\":\"edu reception task\",\"steps\":[{\"macro\":\"hric_round\",\"args\":{\"host\":\"$HOST\",\"host_drink\":\"$DRINK\",\"host_pron\":\"$PRON\",\"host_interest\":\"$INTEREST\",\"living_place\":\"livingroom_door\"}}]}'"
  elif [ -n "$HOST$DRINK" ]; then
    echo "--host / --drink / --pron only apply to edu_reception" >&2; exit 2
  fi
  for a in "${PASS[@]:-}"; do [ -n "$a" ] && LAUNCH_ARGS+=" $a"; done
fi

NAMES=() CMDS=() NOTES=()
add() { NAMES+=("$1"); CMDS+=("$2"); }
base() {
  add estop "python3 tools/estop/estop_node.py --port $(estop_port)"
  # the stock launch file opens /dev/ttyUSB0, which is the RPLIDAR on this robot (udev names: /dev/kobuki, /dev/rplidar): name the port
  add kobuki "ros2 run kobuki_node kobuki_ros_node --ros-args --params-file $HOME/ros2_ws/install/kobuki_node/share/kobuki_node/config/kobuki_node_params.yaml -p device_port:=${KOBUKI_PORT:-/dev/kobuki}"
}
case $mode in
  base) base ;;
  arm)
    NOTES+=("the arm driver must already be running: tools/arm/arm_up.sh in its own terminal (Ctrl+C there parks the arm)")
    add realsense "ros2 launch framework_bringup sensors.launch.py enable_lidar:=false enable_camera:=true"
    add detector "ros2 launch framework_bringup perception.launch.py enable_person:=false enable_face:=false"
    add arm_ext "ros2 launch framework_bringup extensions.launch.py enable_odom:=false enable_pid:=false enable_pose:=false enable_social:=false enable_nav:=false enable_arm:=true"
    [ -n "$OAK" ] && add oak "tools/arm/arm_eye.sh" ;;
  task)
    case " $TASKS " in *" $task "*) ;; *) echo "task NAME must be one of: $TASKS" >&2; exit 2 ;; esac
    case " $ARM_TASKS " in *" $task "*) NOTES+=("this task uses the arm: start tools/arm/arm_up.sh (and tools/arm/arm_eye.sh) first; the arm still only moves when live: true") ;; esac
    base
    case " $ARM_DRIVER_TASKS " in *" $task "*)
      if [ "${NO_ARM:-0}" = 1 ]; then echo "NO_ARM=1: the arm driver is NOT started (arm steps fail at once and the plans skip them)" >&2; continue_without_arm=1; fi
      NOTES+=("the arm driver starts with this task (tools/arm/arm_up.sh): Ctrl+C parks the arm first, which can take up to 2 minutes: do not unplug or cut the 12 V until 'stopped'; the arm still only moves when live: true")
      [ -z "${continue_without_arm:-}" ] && add arm_up "tools/arm/arm_up.sh" ;; esac
    case $task in receptionist|edu_reception) [ -f "$repo/models/drinks.pt" ] && add drinks "ros2 run object_detection object_detection_node --ros-args -r __node:=drink_detection -r objects:=/drinks/objects -r detections/image:=/drinks/image -r object_detection/classes:=/drinks/classes -p model:=$repo/models/drinks.pt -p class_rename:=black_coffee:kopi_o,jasmine_green_tea:green_tea,juice:mix_juice -p image_topic:=$([ $task = edu_reception ] && echo /arm_cam/rgb/image_raw\ -p\ rotate:=180 || echo /camera/camera/color/image_raw)" ;; esac     # a second detector for the nine FINAL drink classes (the ten of the model drinkslatest.pt, jasmine green tea merged into green tea, black coffee = kopi_o, juice = mix_juice): the main one keeps its COCO classes (chairs and couches for the seats)
    add "$task" "ros2 launch framework_bringup $task.launch.py dry_run:=$([ -n "$MOVE" ] && echo false || echo true)$LAUNCH_ARGS" ;;
  *) sed -n 2,12p "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac

[ -n "$RVIZ" ] && add rviz "rviz2 -d $repo/tools/rviz/edu_view.rviz"     # map + costmaps + scan + every camera (tools/rviz/edu_view.rviz)
[ -n "$RVIZ" ] && case $task in edu_luggage|help_me_carry) add followview "python3 $repo/tools/follow_view.py"; add followrqt "ros2 run rqt_image_view rqt_image_view /follow/view" ;; esac     # who it follows: the followed person boxed green
[ -n "$RVIZ" ] && [ "$task" = restaurant ] && { add waveview "python3 $repo/tools/wave_view.py"; add waverqt "ros2 run rqt_image_view rqt_image_view /wave/view"; }     # who has a hand up: green box (the IsPersonWaving test)
[ -n "$RVIZ" ] && [ "$task" = edu_reception ] && { add seatview "python3 $repo/tools/seat_view.py $HOST"; add seatrqt "ros2 run rqt_image_view rqt_image_view /seats/view"; add armview "python3 $repo/tools/arm_view.py"; add armrqt "ros2 run rqt_image_view rqt_image_view /arm/view"; }     # which seats are free (green) / occupied (red)
for n in "${NOTES[@]:-}"; do [ -n "$n" ] && echo "NOTE: $n"; done
for i in "${!NAMES[@]}"; do printf '%-9s %s\n' "${NAMES[$i]}" "${CMDS[$i]}"; done
[ -n "$LIST" ] && exit 0
if [ -n "$MOVE" ]; then
  read -r -p "--move: the robot base and extensions WILL command hardware. Floor clear, hand on the e-stop. Type go: " ok
  [ "$ok" = go ] || { echo "not started"; exit 1; }
fi

logs=/tmp/robot_start
mkdir -p "$logs"
pids=() tails=()
for i in "${!NAMES[@]}"; do
  n=${NAMES[$i]}
  : > "$logs/$n.log"
  # own session: Ctrl+C in this terminal must reach only this script, which then stops each group in order
  [ "$n" = arm_up ] && armidx=${#pids[@]}
  setsid bash -c "cd '$repo'; source env.sh >/dev/null 2>&1; [ -f \"\$HOME/ros2_ws/install/setup.bash\" ] && source \"\$HOME/ros2_ws/install/setup.bash\"; exec ${CMDS[$i]}" \
    > "$logs/$n.log" 2>&1 &
  pids+=($!)
  tail -n0 -F "$logs/$n.log" 2>/dev/null | sed -u "s/^/[$n] /" &
  tails+=($!)
  echo "started $n (pid $!), log $logs/$n.log"
  sleep "${DELAY:-3}"
done

alive() { local p i=0; for p in "${pids[@]}"; do [ "$i" != "${armidx:--1}" ] && kill -0 "$p" 2>/dev/null && return 0; i=$((i+1)); done; return 1; }
cleanup() {
  trap '' INT TERM
  trap - EXIT
  echo; echo "stopping: SIGINT to each program, then SIGTERM, then SIGKILL"
  local p i=0
  # arm_up.sh is a background job here, so it ignores SIGINT: it parks on ONE SIGTERM (a second one stops the driver at once)
  for p in "${pids[@]}"; do if [ "$i" = "${armidx:--1}" ]; then kill -TERM -- "-$p" 2>/dev/null; else kill -INT -- "-$p" 2>/dev/null; fi; i=$((i+1)); done
  i=0
  for _ in $(seq 1 16); do alive || break; sleep 0.5; done
  for p in "${pids[@]}"; do [ "$i" != "${armidx:--1}" ] && kill -TERM -- "-$p" 2>/dev/null; i=$((i+1)); done
  for _ in $(seq 1 8); do alive || break; sleep 0.5; done
  i=0; for p in "${pids[@]}"; do [ "$i" != "${armidx:--1}" ] && kill -KILL -- "-$p" 2>/dev/null; i=$((i+1)); done
  if [ -n "${armidx:-}" ] && kill -0 "${pids[$armidx]}" 2>/dev/null; then
    # arm_up.sh parks the arm slowly and only then stops the driver (torque off drops a raised arm): never TERM/KILL it, a second signal makes it stop the driver at once
    echo "parking the arm (up to 2 minutes): do not unplug or cut the 12 V yet"
    for _ in $(seq 1 240); do kill -0 "${pids[$armidx]}" 2>/dev/null || break; sleep 0.5; done
    kill -0 "${pids[$armidx]}" 2>/dev/null && echo "WARNING: the arm is still parking or the park failed: support the arm; see $logs/arm_up.log"
  fi
  kill "${tails[@]}" 2>/dev/null
  echo stopped
  exit 0
}
trap cleanup INT TERM
echo "running. Ctrl+C stops all of the above. Logs: $logs/"
while alive; do sleep 1; done
cleanup
