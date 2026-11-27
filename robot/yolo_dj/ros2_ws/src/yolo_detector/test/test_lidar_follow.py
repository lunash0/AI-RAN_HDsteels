"""Tests for the pure (ROS-free) following/proximity logic in lidar_follow.py."""
import math

import numpy as np
import pytest

from yolo_detector import lidar_follow as LF

FX, CX0 = 364.07, 333.24
ANGLE_MIN = -math.pi
ANGLE_INC = 0.006544984877109528          # 960 beams, as the real /scan
N = 960


def make_ranges(default=5.0):
    return np.full(N, default, dtype=np.float32)


def idx_of(angle):
    return int(round((angle - ANGLE_MIN) / ANGLE_INC))


# ----------------------------------------------------------------- bearing
def test_bbox_centred_gives_zero_bearing():
    assert LF.bearing_from_bbox(CX0 - 50, CX0 + 50, FX, CX0) == pytest.approx(0.0, abs=1e-6)


def test_bbox_right_of_centre_gives_negative_bearing_clockwise():
    # image x to the right = robot turns clockwise = negative in ROS (CCW positive)
    b = LF.bearing_from_bbox(400, 600, FX, CX0)          # cx = 500
    assert b == pytest.approx(-math.atan2(500 - CX0, FX))
    assert b < 0


def test_head_yaw_is_added_to_bearing():
    b0 = LF.bearing_from_bbox(400, 600, FX, CX0, head_yaw=0.0)
    b1 = LF.bearing_from_bbox(400, 600, FX, CX0, head_yaw=0.2)
    assert b1 - b0 == pytest.approx(0.2)


# ---------------------------------------------------------- person distance
def test_distance_at_bearing_takes_low_percentile_of_window():
    r = make_ranges(5.0)
    i = idx_of(0.3)
    r[i - 3:i + 4] = 2.0                                  # person legs at 2.0 m
    d = LF.lidar_distance_at(r, ANGLE_MIN, ANGLE_INC, bearing=0.3,
                             half_width=math.radians(5), percentile=0.2,
                             r_min=0.05, r_max=4.0)
    assert d == pytest.approx(2.0, abs=1e-3)


def test_distance_ignores_inf_nan_and_out_of_range():
    r = make_ranges(np.inf)
    i = idx_of(0.0)
    r[i - 3:i + 3] = [np.nan, 0.01, 1.5, 1.5, 1.5, 9.0]   # nan, too close, valid x3, too far
    d = LF.lidar_distance_at(r, ANGLE_MIN, ANGLE_INC, bearing=0.0,
                             half_width=math.radians(5), percentile=0.2,
                             r_min=0.05, r_max=4.0)
    assert d == pytest.approx(1.5, abs=1e-3)


def test_distance_none_when_too_few_valid_beams():
    r = make_ranges(np.inf)
    r[idx_of(0.0)] = 1.5                                  # only one valid beam
    d = LF.lidar_distance_at(r, ANGLE_MIN, ANGLE_INC, bearing=0.0,
                             half_width=math.radians(5), percentile=0.2,
                             r_min=0.05, r_max=4.0, min_valid=3)
    assert d is None


# ---------------------------------------------------------------- proximity
def test_proximity_not_blocked_when_front_clear():
    r = make_ranges(5.0)
    blocked, dmin, amin = LF.proximity_check(
        r, ANGLE_MIN, ANGLE_INC, sector_half=math.radians(90),
        stop_dist=1.0, min_beams=2, r_min_valid=0.15, masks=())
    assert blocked is False
    assert dmin == pytest.approx(5.0)


def test_proximity_blocked_by_two_adjacent_close_beams_in_front():
    r = make_ranges(5.0)
    i = idx_of(math.radians(10))
    r[i:i + 2] = 0.9
    blocked, dmin, amin = LF.proximity_check(
        r, ANGLE_MIN, ANGLE_INC, sector_half=math.radians(90),
        stop_dist=1.0, min_beams=2, r_min_valid=0.15, masks=())
    assert blocked is True
    assert dmin == pytest.approx(0.9)
    assert amin == pytest.approx(math.radians(10), abs=ANGLE_INC)


def test_proximity_single_noise_beam_does_not_block():
    r = make_ranges(5.0)
    r[idx_of(0.0)] = 0.5
    blocked, _, _ = LF.proximity_check(
        r, ANGLE_MIN, ANGLE_INC, sector_half=math.radians(90),
        stop_dist=1.0, min_beams=2, r_min_valid=0.15, masks=())
    assert blocked is False


def test_proximity_ignores_obstacle_behind_robot():
    r = make_ranges(5.0)
    i = idx_of(math.radians(170))
    r[i:i + 5] = 0.5
    blocked, _, _ = LF.proximity_check(
        r, ANGLE_MIN, ANGLE_INC, sector_half=math.radians(90),
        stop_dist=1.0, min_beams=2, r_min_valid=0.15, masks=())
    assert blocked is False


def test_proximity_ignores_self_hit_below_min_valid_and_masked_sector():
    r = make_ranges(5.0)
    r[idx_of(0.0):idx_of(0.0) + 4] = 0.10                 # below r_min_valid: robot body
    j = idx_of(math.radians(40))
    r[j:j + 4] = 0.8                                      # inside a mask: e.g. an arm
    blocked, _, _ = LF.proximity_check(
        r, ANGLE_MIN, ANGLE_INC, sector_half=math.radians(90),
        stop_dist=1.0, min_beams=2, r_min_valid=0.15,
        masks=((math.radians(35), math.radians(45)),))
    assert blocked is False


def test_proximity_latch_holds_until_release_distance_for_hold_time():
    latch = LF.ProximityLatch(release_dist=1.15, hold_sec=1.0)
    assert latch.update(blocked=True, min_dist=0.9, now=0.0) is True
    assert latch.update(blocked=False, min_dist=1.05, now=0.5) is True   # cleared but < release
    assert latch.update(blocked=False, min_dist=1.3, now=1.0) is True    # above release, timer starts
    assert latch.update(blocked=False, min_dist=1.3, now=1.5) is True    # only 0.5 s held
    assert latch.update(blocked=False, min_dist=1.3, now=2.05) is False  # released after 1.0 s
    assert latch.update(blocked=False, min_dist=1.3, now=3.0) is False


def test_proximity_latch_timer_resets_if_object_comes_back():
    latch = LF.ProximityLatch(release_dist=1.15, hold_sec=1.0)
    latch.update(True, 0.9, 0.0)
    latch.update(False, 1.3, 1.0)
    latch.update(False, 1.1, 1.6)            # dipped below release -> timer resets
    assert latch.update(False, 1.3, 2.3) is True   # timer restarts here
    assert latch.update(False, 1.3, 2.7) is True   # only 0.4 s since restart
    assert latch.update(False, 1.3, 3.35) is False # 1.05 s since restart


# ---------------------------------------------------------------- follow vx
P = dict(target=1.5, deadband=0.15, kv=0.5, vmax=0.10, slew=0.02,
         min_dist=1.0, max_dist=4.0)


def test_follow_speed_zero_inside_deadband():
    assert LF.follow_speed(dist=1.55, prev_v=0.0, **P) == 0.0


def test_follow_speed_proportional_then_capped():
    assert LF.follow_speed(dist=1.7, prev_v=0.05, **P) == pytest.approx(0.07)   # 0.5*0.2=0.10 -> slew from 0.05 caps at 0.07
    assert LF.follow_speed(dist=3.0, prev_v=0.10, **P) == pytest.approx(0.10)   # 0.75 -> vmax


def test_follow_speed_slew_limits_change_per_tick():
    assert LF.follow_speed(dist=3.0, prev_v=0.0, **P) == pytest.approx(0.02)
    assert LF.follow_speed(dist=1.5, prev_v=0.10, **P) == pytest.approx(0.08)   # decel also slewed


def test_follow_speed_never_reverses():
    assert LF.follow_speed(dist=1.2, prev_v=0.0, **P) == 0.0


def test_follow_speed_zero_when_no_distance_or_out_of_range():
    assert LF.follow_speed(dist=None, prev_v=0.10, **P) == pytest.approx(0.08)  # slews to 0, never jumps
    assert LF.follow_speed(dist=0.5, prev_v=0.0, **P) == 0.0
    assert LF.follow_speed(dist=6.0, prev_v=0.0, **P) == 0.0


# --------------------------------------------------------- odom yaw filter
# The swerve controller's feedback odometry reports hundreds of deg/s while
# the steering modules re-align (drive encoders see the pivot spin), although
# the base does not move. Real yaw rate is <= 0.2 rad/s = 0.002 rad per 100 Hz
# message, so anything far above that is a glitch and must not accumulate.
def test_yaw_delta_passes_small_real_step():
    assert LF.yaw_delta(0.10, 0.102, max_step=0.03) == pytest.approx(0.002)


def test_yaw_delta_wraps_across_pi():
    assert LF.yaw_delta(math.pi - 0.001, -math.pi + 0.001, max_step=0.03) == pytest.approx(0.002)


def test_yaw_delta_rejects_impossible_jump_as_zero():
    assert LF.yaw_delta(0.0, 0.5, max_step=0.03) == 0.0
    assert LF.yaw_delta(0.0, -2.0, max_step=0.03) == 0.0


def test_steering_moving_detects_fast_pivot():
    assert LF.steering_moving([0.0, 0.0, 0.0], thresh=0.5) is False
    assert LF.steering_moving([0.0, 3.1, 0.0], thresh=0.5) is True
    assert LF.steering_moving([0.0, -0.8, 0.0], thresh=0.5) is True


# --------------------------------------------------------- person selection
# Operator decision 2026-09-30: with several people in view, lock onto the
# LEFTMOST one in the image (smallest bbox centre x), not the highest conf.
def test_select_person_picks_leftmost_by_bbox_centre():
    persons = [(0.95, [400, 50, 500, 300], 7),    # centre 450, highest conf
               (0.60, [100, 60, 220, 310], 3),    # centre 160  <- leftmost
               (0.80, [250, 40, 330, 290], 5)]    # centre 290
    assert LF.select_person(persons)[2] == 3


def test_select_person_single_and_empty():
    only = [(0.7, [300, 0, 400, 100], 1)]
    assert LF.select_person(only) is only[0]
    assert LF.select_person([]) is None
