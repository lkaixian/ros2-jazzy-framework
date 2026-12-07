#!/usr/bin/env python3
"""Pre-flight for the vision model: five real-size looks at the llama-server, with the time of each. Run it before the real run (stack up, nothing else asking).

  python3 tools/vlm_check.py [http://127.0.0.1:8080]

Passes (exit 0) when every look answered within 6 s. A first look of 10-30 s means the server was cold: run it again until all five are fast, then start the task.
Anything slower than 6 s when the GPU is idle is a reason NOT to start: restart llama-server, close other GPU programs (nvidia-smi), re-run.
"""
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, __file__.rsplit('/tools/', 1)[0] + '/src/pose_extension')
from pose_extension import vlm  # noqa: E402

url = sys.argv[1] if len(sys.argv) > 1 else 'http://127.0.0.1:8080'
rng, worst = np.random.default_rng(0), 0.0
for i in range(5):
    frame = cv2.GaussianBlur(rng.integers(0, 255, (720, 1280, 3), dtype=np.uint8), (0, 0), 6)
    t0 = time.monotonic()
    try:
        vlm.ask(url, frame, 60.0)
    except RuntimeError as e:
        raise SystemExit(f'look {i + 1}: FAILED: {e}')
    dt = time.monotonic() - t0
    worst = max(worst, dt)
    print(f'look {i + 1}: {dt:.1f} s')
print('OK: the vision model is ready' if worst <= 6.0 else f'SLOW ({worst:.1f} s): do not start yet, see the notes at the top of tools/vlm_check.py')
sys.exit(0 if worst <= 6.0 else 1)
