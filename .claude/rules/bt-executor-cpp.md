---
description: C++ rules for bt_executor / llm_bridge / dstar_lite_planner (BehaviorTree.CPP v4)
paths:
  - "src/bt_executor/**"
  - "src/llm_bridge/**"
  - "src/dstar_lite_planner/**"
---

# C++ packages

- `bt_executor` keeps `dry_run:=true`, `auto_run:=false` defaults. Never change them in code or params.
- BehaviorTree.CPP v4, XML `BTCPP_format="4"`. `tick()`/`onRunning()` never block: return `RUNNING` and resume next tick;
  `onHalted()` must cancel the in-flight DDS goal. `onFeedback`-style callbacks never return `IDLE`.
- Port names: not `name`/`ID`, start with a letter. Ports are strings; blackboard refs are `{name}`.
- Sync vs async must match the catalog `mode` tag (`bt_common/catalog.py`); change both together.
- Build/test: `colcon build --packages-select <pkg>`, then `colcon test --packages-select <pkg> && colcon test-result --verbose`.
- Nav2 custom planner (`dstar_lite_planner`) is a pluginlib plugin: keep `plugins.xml` and the YAML alias in sync.
