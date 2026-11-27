"""base_safety must allow bounded forward linear.x once following is added."""
import pytest

from yolo_detector import base_safety as S


def test_make_twist_default_has_zero_linear():
    t = S.make_twist(0.1)
    assert t.linear.x == 0.0 and t.angular.z == pytest.approx(0.1)


def test_make_twist_accepts_forward_linear_within_cap():
    t = S.make_twist(0.05, 0.08)
    assert t.linear.x == pytest.approx(0.08)
    S.check_twist(t)


def test_make_twist_rejects_reverse():
    with pytest.raises(S.SafetyViolation):
        S.make_twist(0.0, -0.01)


def test_make_twist_rejects_linear_above_cap():
    with pytest.raises(S.SafetyViolation):
        S.make_twist(0.0, S.FOLLOW_MAX_LINEAR_SPEED + 0.01)


def test_prox_stop_dist_is_edge_margin_plus_robot_radius():
    assert S.PROX_STOP_EDGE_DIST == pytest.approx(0.60)
    assert S.PROX_STOP_DIST == pytest.approx(S.ROBOT_RADIUS + 0.60)


def test_follow_range_and_speed_after_2026_09_30_tuning():
    # operator: keep following from just outside the proximity stop out to ~7 m,
    # and double the phase-1 speed cap.
    assert S.FOLLOW_MAX_DIST == pytest.approx(7.0)
    assert S.FOLLOW_MAX_LINEAR_SPEED == pytest.approx(0.40)        # 10-20 operator: x2
