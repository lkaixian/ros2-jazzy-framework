import math

import numpy as np
import pytest
from arm_control.hang import fuse, plan_hang, tilt_up, pitch_of, waypoints
from arm_control.ik import LIMITS
from arm_control.motion import Refused
from arm_control.omx_fk import Arm

CUR = {'joint1': 0.0, 'joint2': 0.0, 'joint3': 0.0, 'joint4': 0.0}
WS = ([0.05, -0.4, -0.3], [0.45, 0.4, 0.4])


def test_the_cameras_must_both_see_the_handle_and_agree():
    p, _ = fuse({'oak': [0.30, 0.0, 0.10], 'realsense': [0.31, 0.01, 0.10]})
    assert np.allclose(p, [0.305, 0.005, 0.10])
    with pytest.raises(Refused, match='not measured by oak'):
        fuse({'oak': None, 'realsense': [0.3, 0, 0.1]})
    with pytest.raises(Refused, match='disagree'):
        fuse({'oak': [0.30, 0.0, 0.10], 'realsense': [0.38, 0.0, 0.10]})


def test_waypoints_go_toward_the_handle_then_through_it_then_up_and_back():
    w = waypoints([0.30, 0.0, 0.10], pre=0.08, through=0.05, lift=0.04)
    assert np.allclose(w['pre'], [0.22, 0, 0.10]) and np.allclose(w['through'], [0.35, 0, 0.10])
    assert np.allclose(w['up'], [0.35, 0, 0.14]) and np.allclose(w['back'], [0.22, 0, 0.14])


def test_plan_reaches_every_point_and_the_fingers_end_up_tilted_up_more_than_they_went_in():
    arm = Arm()
    plan = dict(plan_hang(arm, CUR, [0.28, 0.0, 0.12], LIMITS, *WS))
    assert list(plan) == ['pre', 'through', 'up', 'up_tilted', 'back']
    assert np.allclose(arm.xyz('end_effector_link', plan['through']), [0.33, 0, 0.12], atol=0.004)
    assert pitch_of(arm, plan['up_tilted']) > pitch_of(arm, plan['up']) + math.radians(7)
    assert pitch_of(arm, plan['back']) == pytest.approx(pitch_of(arm, plan['up_tilted']), abs=0.02)
    assert plan['up_tilted']['joint1'] == plan['up']['joint1'] and plan['up_tilted']['joint2'] == plan['up']['joint2']      # only joint 4 turned


def test_tilt_is_refused_when_joint4_has_no_room_and_a_far_handle_is_refused():
    arm = Arm()
    with pytest.raises(Refused, match='cannot tilt'):
        tilt_up(arm, dict(CUR, joint4=1.7), dict(LIMITS, joint4=(1.7, 1.7)), 0.3)
    with pytest.raises(Refused, match='outside the workspace'):
        plan_hang(arm, CUR, [0.60, 0.0, 0.1], LIMITS, *WS)
