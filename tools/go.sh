#!/usr/bin/env bash
# The typed start signal for the edu tasks: run this in a second terminal once everything is up, type go + Enter.
# It publishes on bt/go; transcript_to_task_node then publishes the launch's start_spec (the same plan "start the task" starts).
source "$(dirname "$(readlink -f "$0")")/../env.sh" >/dev/null 2>&1
echo "Everything up and stable? Type GO and press Enter to start the task."
while read -r line; do
  if [[ ${line,,} == go ]]; then
    timeout 15 ros2 topic pub --once -w 1 /bt/go std_msgs/msg/String "{data: go}" >/dev/null && echo "GO sent." || echo "GO not delivered: is the launch up?"
    break
  fi
  echo "type go to start (got: $line)"
done
