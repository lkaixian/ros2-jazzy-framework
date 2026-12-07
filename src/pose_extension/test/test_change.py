import numpy as np

from pose_extension.change import picture_change, scan_change


def test_picture_change_sees_a_moved_white_block_not_noise():
    base = np.full((60, 80), 100, np.uint8)
    noisy = base + np.random.default_rng(0).integers(-5, 6, base.shape).astype(np.uint8)
    moved = base.copy()
    moved[10:40, 10:40] = 250
    assert picture_change(base, noisy) < 0.01
    assert picture_change(base, moved) > 0.15


def test_scan_change_counts_beams_that_moved_and_no_echo_as_far():
    base = np.full(360, 3.0)
    door = base.copy()
    door[100:130] = 6.0
    echo = base.copy()
    echo[0:5] = np.inf
    assert scan_change(base, base + 0.05) == 0
    assert scan_change(base, door) == 30
    assert scan_change(base, echo) == 5
    assert scan_change(base, base[:100]) == 0


def test_locate_answer_is_a_position_or_none():
    from pose_extension.vlm import parse_locate
    assert parse_locate('```json\n{"x": 0.3}\n```') == 0.3
    assert parse_locate('{"x": -1}') is None
    assert parse_locate('no idea') is None
