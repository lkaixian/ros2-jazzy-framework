"""A bag handle is a loop: the middle of its box is the wall behind it, the straps sit at the edges."""
import numpy as np
from arm_control.hand_eye import box_depth_m


def test_a_handle_box_reads_the_straps_not_the_wall_when_the_whole_box_is_used():
    depth = np.full((480, 640), 1800, np.uint16)                 # the wall 1.8 m away
    depth[150:290, 280:292] = 700                                # left strap at 0.7 m
    depth[150:290, 380:392] = 700                                # right strap
    box = (273, 147, 400, 271)
    assert box_depth_m(depth, box, 640, 480, 0) > 1.5            # the default centre window sees only the wall
    assert abs(box_depth_m(depth, box, 640, 480, 0, frac=1.0) - 0.7) < 0.01
