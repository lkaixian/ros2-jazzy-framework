---
description: Add a BT node to an existing extension (manifest entry, handler, test, docs, macro).
argument-hint: "<extension_pkg> <NodeName> <Action|Condition>"
allowed-tools: ["Bash", "Read", "Write", "Edit"]
---

Add a node to an existing `src/<extension_pkg>` (ask if args are missing). Follow `.claude/rules/extensions.md` and `docs/writing-an-extension.md`.

1. Read the package's `config/<pkg>.yaml` and its `*_node.py`; mirror the closest existing node.
2. Add the manifest entry (ports, description incl. when NOT to use it, `out_*` ports).
3. Add the handler to `self.handlers`, validate ports with `port_*`, poll `ctl.cancelled`; motion only via `cmd_vel_mux`.
4. Add a hardware-free unit test next to the package.
5. Regenerate `docs/node-catalog.md` (`python3 tools/gen_reference_docs.py`); add a macro to `param/macros.yaml` only if the LLM should use it.
6. Run `python3 -m pytest src/<pkg>/test src/bt_common/test src/bt_validator/test -q`, `python3 -m flake8 <touched>`,
   `ros2 run framework_bringup check_params`.
7. Report files touched and the test counts. Do not run the node against a robot.

New *core* nodes (C++ in `bt_executor`) are rarer: also update `core_nodes.yaml`, the catalog mode tag, and `docs/node-catalog.md`.
