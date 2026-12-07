"""Did the scene change since the baseline? The door being opened is seen as a change of the picture (a white cardboard moves) and of the lidar ranges."""
import numpy as np


def picture_change(base, cur, thresh=30):
    """Share (0..1) of pixels whose grey value moved by more than `thresh`; both are same-size uint8 greys."""
    return float((np.abs(base.astype(np.int16) - cur.astype(np.int16)) > thresh).mean())


def scan_change(base, cur, delta=0.4, far=12.0):
    """Number of beams whose range moved by more than `delta` m; no echo (nan / inf) counts as `far`."""
    a, b = (np.nan_to_num(np.asarray(x, dtype=float), nan=far, posinf=far, neginf=far).clip(0, far) for x in (base, cur))
    return int((np.abs(a - b) > delta).sum()) if a.shape == b.shape else 0
