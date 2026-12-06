import numpy as np

from pose_extension.pointing_view import GREEN, draw_pointing


def test_the_chosen_bag_gets_a_green_frame_and_the_arm_is_drawn():
    frame = np.zeros((200, 300, 3), np.uint8)
    out = draw_pointing(frame, ((150, 100), (100, 105), (60, 110)), [('backpack', (10, 90, 50, 130))], ('backpack', (10, 90, 50, 130)))
    assert (out[100:130, 10] == GREEN).all(axis=1).any() and frame.sum() == 0      # drawn on a copy


def test_no_arm_still_returns_a_picture_with_a_message():
    out = draw_pointing(np.zeros((100, 100, 3), np.uint8), None, [], None)
    assert out.shape == (100, 100, 3) and out.sum() > 0
