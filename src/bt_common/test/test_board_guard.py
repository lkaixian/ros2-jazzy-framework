import numpy as np
from bt_common.board_guard import BoardState, yellow_board
from bt_common.cmd_vel_mux import board_limit
from geometry_msgs.msg import Twist


def frame(box=None, colour=(0, 220, 255)):      # BGR: (0,220,255) is yellow
    f = np.full((240, 320, 3), 90, np.uint8)
    if box:
        x0, y0, x1, y1 = box
        f[y0:y1, x0:x1] = colour
    return f


def test_a_big_yellow_rectangle_is_a_board_but_a_small_patch_or_other_colour_is_not():
    assert yellow_board(frame((80, 40, 240, 200)))
    assert not yellow_board(frame((10, 10, 40, 40)))                          # a yellow patch the size of a logo
    assert not yellow_board(frame((80, 40, 240, 200), colour=(200, 80, 0)))   # a blue board
    assert not yellow_board(frame())


def test_it_stops_after_three_frames_and_goes_only_after_the_board_is_gone_for_1_5_s():
    s = BoardState(hold=3, clear_sec=1.5)
    assert [s.update(True, t) for t in (0.0, 0.1, 0.2)] == [False, False, True]
    assert s.update(False, 0.5) and s.update(False, 1.6)                       # one or two missed frames: still stopped
    assert not s.update(False, 1.8)                                            # 1.6 s after the last sighting: free
    assert not s.update(True, 2.0)                                             # a single glimpse does not stop it again


def test_the_mux_zeroes_all_motion_while_the_board_message_is_fresh_and_ignores_a_stale_one():
    t = Twist()
    t.linear.x, t.angular.z = 0.2, 0.5
    assert board_limit(t, True, 10.0, 10.2).linear.x == 0.0 and t.angular.z == 0.0
    t.linear.x, t.angular.z = 0.2, 0.5
    assert board_limit(t, True, 10.0, 11.0).linear.x == 0.2                    # silent node: unchanged
    assert board_limit(t, False, 10.0, 10.1).angular.z == 0.5


def test_a_board_held_right_in_front_of_the_lens_fills_the_whole_picture_and_counts():
    assert yellow_board(frame((0, 0, 320, 240)))
    assert yellow_board(frame((0, 0, 320, 240), colour=(0, 150, 190)))        # the same board in its own shadow
