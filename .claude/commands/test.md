---
description: Run tests for a package (pytest fast loop or colcon) and report counts.
argument-hint: "<package> [-k pattern]  (empty = every src/*/test python test, as CI does)"
allowed-tools: ["Bash"]
---

`source env.sh` first, same shell command.

* `<package>` given, Python package: `python3 -m pytest src/<pkg>/test -q [-k pattern]`.
* `<package>` given, C++ package (`llm_bridge`, `bt_executor`, `dstar_lite_planner`):
  `colcon test --packages-select <pkg> && colcon test-result --verbose`.
* Empty: `ls src/*/test/test_*.py | grep -vE "test_(flake8|pep257|copyright)" | xargs python3 -m pytest -q -p no:cacheprovider`.

Report passed/failed/skipped counts and the exit code; list the first 3 failing test IDs with a re-run command.
Never claim success without counts. Integration sims in `tools/integration/` are run separately (see `docs/testing-and-ci.md`).
