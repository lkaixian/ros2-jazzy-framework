---
description: Build one or more packages of this workspace and report the outcome.
argument-hint: "<package> [more packages]  (empty = whole workspace)"
allowed-tools: ["Bash"]
---

Build from the repo root (`/home/ubuntu/ros2-jazzy-framework`, contains `src/`).

1. `source env.sh` first (system Python first, ROS, install/, CycloneDDS config) in the same shell command.
2. `$ARGUMENTS` empty -> `colcon build --event-handlers console_cohesion+`; otherwise
   `colcon build --packages-select $ARGUMENTS --event-handlers console_cohesion+`
   (add `--packages-up-to` only if dependents are stale).
3. On failure show the last ~40 lines of `log/latest_build/<pkg>/stderr.log`.
4. On success remind to re-source `env.sh`.

Do not delete `build/`, `install/`, `log/` without asking. Only C++ packages need a build to pick up changes:
`llm_bridge`, `bt_executor`, `dstar_lite_planner`; Python edits are picked up by pytest directly.
