"""Unit tests for the obstacle-escape helpers in lidar_follow (no ROS needed)."""
import math

import numpy as np
import pytest

from yolo_detector import lidar_follow as LF

N = 960
A_MIN = -math.pi
INC = 2 * math.pi / N


def scan(default=10.0):
    return np.full(N, default)


def put(r, a0_deg, a1_deg, dist):
    """Set beams between two angles (deg, base_link) to dist."""
    for i in range(N):
        a = math.degrees(A_MIN + i * INC)
        if a0_deg <= a <= a1_deg:
            r[i] = dist
    return r


# ------------------------------------------------------------- sector_min
def test_sector_min_free_returns_cap():
    assert LF.sector_min(scan(math.inf), A_MIN, INC, 0.0, math.radians(30), 0.15, 2, 20.0) == 20.0


def test_sector_min_sees_wall_ahead():
    r = put(scan(), -20, 20, 0.9)
    assert LF.sector_min(r, A_MIN, INC, 0.0, math.radians(30), 0.15, 2) == pytest.approx(0.9)


def test_sector_min_ignores_single_noisy_beam():
    r = scan()
    r[N // 2] = 0.3                      # one beam straight ahead
    assert LF.sector_min(r, A_MIN, INC, 0.0, math.radians(30), 0.15, 2) == pytest.approx(10.0)


def test_sector_min_ignores_self_hits_below_rmin():
    r = put(scan(), -10, 10, 0.10)       # robot body
    assert LF.sector_min(r, A_MIN, INC, 0.0, math.radians(30), 0.15, 2) == pytest.approx(10.0)


def test_sector_min_rear_wraps_pi():
    r = put(scan(), 170, 180, 0.5)
    r = put(r, -180, -170, 0.5)
    assert LF.sector_min(r, A_MIN, INC, math.pi, math.radians(60), 0.15, 2) == pytest.approx(0.5)
    # the front does not see it
    assert LF.sector_min(r, A_MIN, INC, 0.0, math.radians(60), 0.15, 2) == pytest.approx(10.0)


# ------------------------------------------------------ sector_free_score
def test_free_score_left_vs_right():
    r = put(scan(), 20, 100, 0.8)        # wall on the left
    left = LF.sector_free_score(r, A_MIN, INC, math.radians(60), math.radians(40), 0.15, 3.0)
    right = LF.sector_free_score(r, A_MIN, INC, -math.radians(60), math.radians(40), 0.15, 3.0)
    assert left < 1.0 and right == pytest.approx(3.0)


# ----------------------------------------------------- obstacle_is_person
def test_person_match():
    assert LF.obstacle_is_person(math.radians(5), 0.95, math.radians(0), 1.0, True,
                                 math.radians(15), 0.35)


def test_person_not_fresh_is_obstacle():
    assert not LF.obstacle_is_person(math.radians(5), 0.95, math.radians(0), 1.0, False,
                                     math.radians(15), 0.35)


def test_wall_beside_person_is_obstacle():
    # person straight ahead at 2.5 m, wall hit at -40 deg 0.9 m
    assert not LF.obstacle_is_person(math.radians(-40), 0.9, 0.0, 2.5, True,
                                     math.radians(15), 0.35)


def test_no_person_is_obstacle():
    assert not LF.obstacle_is_person(0.0, 0.9, None, None, True, math.radians(15), 0.35)


# ----------------------------------------------------- choose_escape_turn
PERP = math.radians(10)


def test_slanted_wall_on_left_turns_right():
    d, _ = LF.choose_escape_turn(math.radians(35), 1.0, 1.0, PERP)
    assert d == -1


def test_slanted_wall_on_right_turns_left():
    d, _ = LF.choose_escape_turn(math.radians(-35), 1.0, 1.0, PERP)
    assert d == 1


def test_slant_beats_openness():
    # approach angle decides even if the other side looks more open
    d, _ = LF.choose_escape_turn(math.radians(30), 3.0, 0.5, PERP)
    assert d == -1


def test_head_on_goes_to_open_side():
    assert LF.choose_escape_turn(math.radians(3), 0.8, 2.5, PERP, None, 0.15)[0] == -1
    assert LF.choose_escape_turn(math.radians(-3), 2.5, 0.8, PERP, None, 0.15)[0] == 1


def test_head_on_tie_follows_person_then_left():
    assert LF.choose_escape_turn(0.0, 2.0, 2.05, PERP, math.radians(-20), 0.15)[0] == -1
    assert LF.choose_escape_turn(0.0, 2.0, 2.05, PERP, None, 0.15)[0] == 1


# 2026-10-19: the way the robot was going wins (person side, then course)
def test_person_side_beats_slant_and_openness():
    # wall front-right would say "turn left", the person is on the right
    assert LF.choose_escape_turn(math.radians(-35), 3.0, 0.5, PERP, math.radians(-25), 0.15)[0] == -1


def test_person_dead_ahead_falls_back_to_old_rules():
    assert LF.choose_escape_turn(math.radians(35), 1.0, 1.0, PERP, math.radians(2), 0.15)[0] == -1


def test_course_used_without_person():
    assert LF.choose_escape_turn(math.radians(35), 1.0, 1.0, PERP, None, 0.15, 0.4)[0] == 1
    assert LF.choose_escape_turn(math.radians(-35), 1.0, 1.0, PERP, None, 0.15, -0.4)[0] == -1


def test_no_person_no_course_is_old_behaviour():
    assert LF.choose_escape_turn(math.radians(35), 1.0, 1.0, PERP, None, 0.15, None)[0] == -1


# ---------------------------------------------------------- EscapeBudget
def test_budget_limits_and_recovers():
    b = LF.EscapeBudget(3, 60.0)
    for t in (0.0, 10.0, 20.0):
        assert b.can_try(t)
        b.record(t)
    assert not b.can_try(30.0)
    assert b.can_try(61.0)           # the first attempt aged out


# ---------------------------------------------------------- corridor_check
def test_corridor_blocks_object_in_path():
    r = put(scan(), -5, 5, 0.8)
    blocked, x = LF.corridor_check(r, A_MIN, INC, 1.0, 0.55, 0.15, 2)
    assert blocked and x == pytest.approx(0.8, abs=0.01)


def test_corridor_ignores_pillar_beside():
    # pillar at 0.8 m, 50 deg to the left: y = 0.61 > 0.55
    r = put(scan(), 48, 52, 0.8)
    assert not LF.corridor_check(r, A_MIN, INC, 1.0, 0.55, 0.15, 2)[0]


def test_corridor_ignores_things_behind():
    r = put(scan(), 170, 180, 0.5)
    assert not LF.corridor_check(r, A_MIN, INC, 1.0, 0.55, 0.15, 2)[0]


# ------------------------------------------------- self-hit zones (body)
ZONES = ((math.radians(-162), math.radians(-153), 0.33),
         (math.radians(153), math.radians(173), 0.33))


def test_body_hits_ignored_everywhere():
    r = put(scan(), -160, -155, 0.27)
    r = put(r, 157, 161, 0.28)
    assert LF.sector_min(r, A_MIN, INC, math.pi, math.radians(60), 0.15, 2, ignore=ZONES) == pytest.approx(10.0)
    assert LF.sector_min(r, A_MIN, INC, 0.0, math.pi, 0.15, 2, ignore=ZONES) == pytest.approx(10.0)
    # without the zones the body would block the rear
    assert LF.sector_min(r, A_MIN, INC, math.pi, math.radians(60), 0.15, 2) < 0.3


def test_real_object_in_body_direction_still_seen():
    r = put(scan(), -160, -155, 0.27)          # body
    r = put(r, -159, -156, 0.60)               # chair behind, same bearing, farther
    assert LF.sector_min(r, A_MIN, INC, math.pi, math.radians(60), 0.15, 2, ignore=ZONES) == pytest.approx(0.60)


# ------------------------------------------- full-circle window (bug 10-12)
@pytest.mark.parametrize('deg', [-170, -90, 0, 45, 90, 179])
def test_full_circle_sees_everything(deg):
    r = put(scan(), deg - 2, deg + 2, 0.45)
    assert LF.sector_min(r, A_MIN, INC, 0.0, math.pi, 0.15, 2) == pytest.approx(0.45)


@pytest.mark.parametrize('inc', [2 * math.pi / 960 * 0.99999, 2 * math.pi / 960, 2 * math.pi / 959])
def test_full_circle_with_real_increments(inc):
    r = np.full(N, 10.0)
    i = int(round((math.radians(155) - A_MIN) / inc)) % N
    r[i - 3:i + 3] = 0.43
    assert LF.sector_min(r, A_MIN, inc, 0.0, math.pi, 0.15, 2) == pytest.approx(0.43)


# ------------------------------------------------- heading search (front 180)
def seg_scan(segs, n=N):
    """Ray-cast line segments (robot at origin, heading +x) into a scan."""
    out = np.full(n, np.inf)
    for i in range(n):
        a = A_MIN + i * INC
        dx, dy = math.cos(a), math.sin(a)
        for (x1, y1, x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = (x1 * ey - y1 * ex) / den
            u = (x1 * dy - y1 * dx) / den
            if t > 0 and 0 <= u <= 1:
                out[i] = min(out[i], t)
    return out


def pick(r, pref):
    cl = LF.heading_clearances(r, A_MIN, INC, 0.15, 0.55, math.radians(90), math.radians(5))
    return LF.choose_escape_heading(cl, pref, 1.5, math.radians(25))


def test_preferred_side_used_when_open():
    r = seg_scan([(1.3, -0.4, 1.3, 0.4)])          # box straight ahead, both sides open
    th, _ = pick(r, -1)
    assert th is not None and th < 0 and math.degrees(th) >= -60


def test_user_case_right_wall_close_left_open():
    # object ahead, right wall close (y=-0.75), left wide open; preferred side = RIGHT
    r = seg_scan([(1.3, -0.75, 1.3, 0.3), (-3, -0.75, 4, -0.75)])
    th, why = pick(r, -1)
    assert th is not None and th > 0, why            # falls back to the open LEFT side


def test_front_blocked_everywhere_holds():
    r = seg_scan([(1.0, -3, 1.0, 3), (-3, 0.9, 1.0, 0.9), (-3, -0.9, 1.0, -0.9)])
    th, why = pick(r, 1)
    assert th is None and 'blocked' in why


def test_things_behind_are_ignored():
    r = seg_scan([(1.3, -0.4, 1.3, 0.4), (-0.5, -3, -0.5, 3)])   # wall right behind the robot
    th, _ = pick(r, 1)
    assert th is not None and th > 0


def test_describe_open():
    cl = [(math.radians(d), 5.0 if d < -40 or d > 30 else 0.5) for d in range(-90, 95, 5)]
    assert LF.describe_open(cl, 1.5) == '-90..-45,+35..+90'


def test_side_headings_ignore_points_behind():
    # wall right behind + a rear attachment at 155 deg 0.42 m: +-90 deg headings stay open
    r = seg_scan([(-0.5, -3, -0.5, 3)])
    r = put(r, 153, 156, 0.42)
    cl = dict((round(math.degrees(t)), c) for t, c in
              LF.heading_clearances(r, A_MIN, INC, 0.15, 0.55, math.radians(90), math.radians(5)))
    assert cl[90] >= 1.5 and cl[-90] >= 1.5


# 2026-10-19: rotating in place uses a shorter release distance
def test_latch_release_distance_override():
    latch = LF.ProximityLatch(1.15, 1.0)
    assert latch.update(True, 0.45, 0.0)
    assert latch.update(False, 0.70, 0.1)                     # default 1.15: still held
    assert latch.update(False, 0.70, 0.2, release_dist=0.65)  # clear timer starts
    assert not latch.update(False, 0.70, 1.3, release_dist=0.65)
