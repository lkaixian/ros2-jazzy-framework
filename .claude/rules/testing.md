---
description: How to test changes in this workspace
paths:
  - "**/test/**"
  - "tools/integration/**"
  - ".github/**"
---

# Testing

- Fast loop for a Python package: `python3 -m pytest src/<pkg>/test -q` (after `source env.sh`). Lint: `python3 -m flake8 src tools` (config in `.flake8`, 140 cols).
- CI runs every `src/*/test/test_*.py` except flake8/pep257/copyright tests; keep new tests hardware-free.
- Integration sims: `tools/integration/`, one `ROS_DOMAIN_ID` each, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. Read `docs/testing-and-ci.md`
  (kill/reset/discovery-race gotchas) before writing one. Never use the robot's domain.
- Do not sleep a fixed time; wait on a future/condition. Do not claim tests pass without counts and exit code.
- Nothing here has run on a real arm, second machine or real mic audio; do not state otherwise (`docs/status.md`).
