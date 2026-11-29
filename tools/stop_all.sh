#!/usr/bin/env bash
# Stop everything this project started: ros2 launches, the framework/driver nodes, the e-stop reader, llama-server, dash/web_dash, the arm driver.
#   tools/stop_all.sh -n     only list what would be stopped
#   tools/stop_all.sh        Ctrl+C (SIGINT) everything, wait 4 s, then SIGTERM what is left, wait 4 s, then SIGKILL
#                            (a llama-server that has a client connected can sit on SIGINT; SIGTERM stops it cleanly)
# The arm is special: stopping its driver turns the torque off (a raised arm drops). tools/arm/arm_up.sh parks the arm slowly first, so it
# gets ONE SIGTERM and is never TERMed/KILLed (a second signal makes it stop the driver at once); the script waits up to 2 minutes for it.
# Matches only this workspace's install, ~/ros2_ws drivers (kobuki, sllidar), `ros2 launch`, llama-server and the stock Nav2/slam_toolbox/tf2_ros nodes
# (a launch that dies can orphan those: a stale lifecycle_manager spun at 70% CPU and fought the next run).
PAT='ros2-jazzy-framework/install|ros2_ws/install|bin/ros2 launch|llama-server|/opt/ros/jazzy/lib/(nav2_|slam_toolbox|tf2_ros|controller_manager|realsense2_camera|rclcpp_components)|tools/estop/estop_node.py|tools/arm/arm_up.sh'
SLOW='arm_up.sh|open_manipulator|ros2_control_node'      # the arm: parks before it stops
list() { ps -eo pid,args | grep -E "$PAT" | grep -vE "grep|stop_all|bash -c" | awk '{print $1}'; }
cmd() { tr '\0' ' ' < /proc/$1/cmdline 2>/dev/null; }
slow() { for p in $(list); do cmd "$p" | grep -qE "$SLOW" && echo "$p"; done; }
fast() { for p in $(list); do cmd "$p" | grep -qE "$SLOW" || echo "$p"; done; }
show() { for p in $(list); do printf '%7s  %s\n' "$p" "$(cmd "$p" | cut -c1-110)"; done; }

if [ -z "$(list)" ]; then echo "nothing running"; exit 0; fi
show
[ "$1" = "-n" ] && exit 0
parker=$(for p in $(slow); do cmd "$p" | grep -q arm_up.sh && echo "$p"; done)
if [ -n "$parker" ]; then kill -TERM $parker 2>/dev/null; echo "arm: parking it before its driver stops (up to 2 minutes): do not cut the 12 V yet"      # TERM, once: arm_up.sh started as a background job ignores INT
elif [ -n "$(slow)" ]; then echo "WARNING: an arm driver is running without arm_up.sh: stopping it turns the torque off. The arm must be folded at rest or supported."; kill -INT $(slow) 2>/dev/null; fi
kill -INT $(fast) 2>/dev/null
for _ in $(seq 1 8); do [ -z "$(fast)" ] && break; sleep 0.5; done
if [ -n "$(fast)" ]; then echo "still running after 4 s, sending SIGTERM:"; for p in $(fast); do printf '%7s  %s\n' "$p" "$(cmd "$p" | cut -c1-110)"; done; kill -TERM $(fast) 2>/dev/null; fi
for _ in $(seq 1 8); do [ -z "$(fast)" ] && break; sleep 0.5; done
if [ -n "$(fast)" ]; then echo "still running after 8 s, sending SIGKILL:"; kill -KILL $(fast) 2>/dev/null; fi
for _ in $(seq 1 240); do [ -z "$(slow)" ] && break; sleep 0.5; done
if [ -n "$(slow)" ]; then echo "WARNING: the arm driver is still up (parking or the park failed): support the arm; not signalled again"; show; exit 1; fi
echo "stopped"
