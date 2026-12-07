import importlib.util
import os

import numpy as np

spec = importlib.util.spec_from_file_location('map_check', os.path.join(os.path.dirname(__file__), '..', '..', '..', 'tools', 'map_check.py'))
mc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mc)


def room(gap=False):
    g = np.full((60, 60), mc.UNK, dtype=np.int8)
    g[10:50, 10:50] = mc.FREE
    g[10, 10:50] = g[49, 10:50] = g[10:50, 10] = g[10:50, 49] = mc.OCC      # walls
    if gap:
        g[49, 25:35] = mc.FREE       # a door never closed: free cells touching unknown
    g[30, 30] = mc.OCC               # a dot in the middle
    return g


def test_a_closed_room_has_no_openings_and_one_speckle():
    r = mc.analyse(room(), 0.05, -1.0, -1.0)
    assert r['openings'] == [] and r['speckles'] == 1


def test_a_gap_in_the_wall_is_found_with_its_position_and_width():
    r = mc.analyse(room(gap=True), 0.05, -1.0, -1.0)
    assert len(r['openings']) == 1
    x, y, w = r['openings'][0]
    assert abs(x - (-1.0 + 30.5 * 0.05)) < 0.1 and abs(y - (-1.0 + 49.5 * 0.05)) < 0.1 and w >= 0.4
