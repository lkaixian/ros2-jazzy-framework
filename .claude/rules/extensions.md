---
description: Writing BT nodes as extensions (manifest + handler) in this framework
paths:
  - "src/*_extension/**"
  - "src/bt_common/**"
  - "src/framework_bringup/**"
---

# Extensions and BT nodes

BT nodes here are almost never hand-written C++ classes. An extension is a YAML manifest plus a Python handler;
`bt_executor` registers every manifest node as one generic async `ExtNode`. Full guide: `docs/writing-an-extension.md`.

- Manifest: `config/<pkg>.yaml`; `category` is `Action` or `Condition`; `name`/`ID` are reserved port names; ports start with a letter.
  The description is what the LLM reads: say what the node does, when NOT to use it, and what `out_*` ports return.
- Handler: subclass `ExtensionExecutor` (`bt_common.executor_node`), return `(ok, msg)` or `(ok, msg, {"out_x": v})`.
  Validate ports with `port_float/port_str/port_bool` (ranges). Poll `ctl.cancelled` in any loop; halts and safety stops arrive as cancels.
- Anything that moves the robot publishes to a `*/cmd_vel` topic that `cmd_vel_mux` listens to (add a priority in `cmd_vel_mux.yaml`),
  never directly to the robot. Use `ScanGuard` for lidar clearance. Do not relax a limit or latch to make a run pass.
- New node checklist: manifest entry, handler + unit test, `docs/node-catalog.md` (regenerate: `python3 tools/gen_reference_docs.py`),
  a macro in `framework_bringup/param/macros.yaml` (+ `example_args`, + `whitelist:`) if the LLM should use it,
  then `python3 -m pytest src/bt_common/test src/bt_validator/test -q` (`test_macro_library.py`, `test_validate.py` must stay green) and
  `ros2 run framework_bringup check_params`.
- Core (non-extension) nodes live in `src/bt_common/config/core_nodes.yaml` (tag `mode: sync|async`) and `bt_executor` C++.
