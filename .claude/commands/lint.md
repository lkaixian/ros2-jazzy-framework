---
description: Run flake8 (repo config) on the repo or on given files.
argument-hint: "[files...]"
allowed-tools: ["Bash"]
---

Run `python3 -m flake8 $ARGUMENTS` (empty -> `python3 -m flake8 src tools`, exactly what CI runs; config in `.flake8`).
Fix root causes; do not add `# noqa` or widen ignores without a reason. For C++ files, match the surrounding style
(no formatter is configured). Report `N files, M issues`.
