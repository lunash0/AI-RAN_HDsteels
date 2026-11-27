"""Person distance by lidar cluster <-> bbox (2026-10-14, senior's method).

Synthetic scans are ray-cast against circles (legs, chair legs) and wall
segments with the real /scan geometry (960 beams from -pi, base_link).
"""
import math

import numpy as np
import pytest

from yolo_detector import base_safety as S
from yolo_detector import lidar_follow as LF

ANGLE_MIN = -math.pi
ANGLE_INC = 2.0 * math.pi / 960
N = 960
FX, CX = 364.07, 333.24          # 672-wide working image
R_MIN, R_MAX = 0.15, S.FOLLOW_MAX_DIST


def raycast(circles=(), walls=(), far=np.inf):
    """ranges for circles [(x, y, r)] and wall segments [((x1, y1), (x2, y2))]."""
    out = np.full(N, far, dtype=np.float64)
    for i in range(N):
        a = ANGLE_MIN + ANGLE_INC * i
        d = np.array([math.cos(a), math.sin(a)])
        best = out[i]
        for cx, cy, r in circles:
            b = d @ np.array([cx, cy])
            c = cx * cx + cy * cy - r * r
            disc = b * b - c
            if disc >= 0:
                t = b - math.sqrt(disc)
                if 0 < t < best:
                    best = t
        for (x1, y1), (x2, y2) in walls:
            e = np.array([x2 - x1, y2 - y1])
            m = np.array([[d[0], -e[0]], [d[1], -e[1]]])
            if abs(np.linalg.det(m)) < 1e-12:
                continue
            t, s = np.linalg.solve(m, np.array([x1, y1]))
            if t > 0 and 0 <= s <= 1 and t < best:
                best = t
        out[i] = best
    return out


def legs(x, y, spread=0.12, r=0.06):
    """Two legs of a person standing at (x, y), facing the robot."""
    a = math.atan2(y, x) + math.pi / 2
    dx, dy = math.cos(a) * spread, math.sin(a) * spread
    return [(x + dx, y + dy, r), (x - dx, y - dy, r)]


def pose(lift=0.0, pitch=0.0, yaw=0.0):
    return LF.camera_pose(lift, pitch, yaw, S.URDF_ARM_BASE_XYZ, S.URDF_HEAD1_XYZ,
                          S.URDF_HEAD2_XYZ, S.URDF_CAM_XYZ, S.URDF_OPTICAL_RPY)


def u_of_factory(R, p):
    return lambda xs, ys: LF.project_u(xs, ys, S.LIDAR_PLANE_Z, R, p, FX, CX)


def bbox_for(x, y, R, p, half_width=0.25):
    """Image columns a YOLO box would span for a person at (x, y)."""
    a = math.atan2(y, x) + math.pi / 2
    xs = np.array([x + math.cos(a) * half_width, x - math.cos(a) * half_width])
    ys = np.array([y + math.sin(a) * half_width, y - math.sin(a) * half_width])
    u = u_of_factory(R, p)(xs, ys)
    return float(np.min(u)), float(np.max(u))


def clusters_of(ranges):
    return LF.scan_clusters(ranges, ANGLE_MIN, ANGLE_INC, R_MIN, R_MAX, S.CLUSTER_HALF_RAD,
                            S.CLUSTER_JUMP_ABS, S.CLUSTER_JUMP_REL, S.CLUSTER_MAX_GAP,
                            S.CLUSTER_MIN_POINTS)


def associate(ranges, x1, x2, R, p, prev=None):
    return LF.associate_person(clusters_of(ranges), x1, x2, u_of_factory(R, p), prev,
                               S.CLUSTER_MIN_INSIDE, S.CLUSTER_MAX_WIDTH,
                               S.CLUSTER_MARGIN_PX, S.CLUSTER_GATE, S.CLUSTER_MERGE_DIST)


# ------------------------------------------------------------ camera pose
def test_camera_pose_rest_height_and_axes():
    R, p = pose()
    assert p[2] == pytest.approx(1.5768, abs=1e-3)         # ~1.58 m above base_link
    assert p[0] == pytest.approx(0.0934, abs=1e-3)
    np.testing.assert_allclose(R[:, 2], [1, 0, 0], atol=1e-9)   # optical z = forward
    np.testing.assert_allclose(R[:, 0], [0, -1, 0], atol=1e-9)  # optical x = right


def test_projection_left_is_smaller_u():
    R, p = pose()
    u = LF.project_u(np.array([3.0, 3.0]), np.array([0.5, -0.5]), S.LIDAR_PLANE_Z,
                     R, p, FX, CX)
    assert u[0] < CX < u[1]


def test_projection_matches_bearing_formula_far_away():
    # far away the camera offset is negligible: same as bearing_from_bbox
    R, p = pose()
    for deg in (-30, -10, 0, 15, 35):
        a = math.radians(deg)
        u = LF.project_u(np.array([8 * math.cos(a)]), np.array([8 * math.sin(a)]),
                         S.LIDAR_PLANE_Z, R, p, FX, CX)[0]
        assert LF.bearing_from_bbox(u, u, FX, CX) == pytest.approx(a, abs=math.radians(0.5))


def test_head_yaw_moves_the_projection():
    a = math.radians(15)
    xs, ys = np.array([4 * math.cos(a)]), np.array([4 * math.sin(a)])
    R0, p0 = pose()
    R1, p1 = pose(yaw=a)
    u0 = LF.project_u(xs, ys, S.LIDAR_PLANE_Z, R0, p0, FX, CX)[0]
    u1 = LF.project_u(xs, ys, S.LIDAR_PLANE_Z, R1, p1, FX, CX)[0]
    assert u0 < CX - 50                      # off to the left with the head straight
    assert abs(u1 - CX) < 10                 # centred once the head turns to it


def test_point_behind_camera_is_nan():
    R, p = pose()
    u = LF.project_u(np.array([-2.0]), np.array([0.0]), S.LIDAR_PLANE_Z, R, p, FX, CX)
    assert np.isnan(u[0])


# ------------------------------------------------------------ clustering
def test_clusters_separate_legs_from_wall():
    ranges = raycast(legs(2.0, 0.0), walls=[((3.0, -3.0), (3.0, 3.0))])
    cl = clusters_of(ranges)
    widths = sorted(math.hypot(xs[-1] - xs[0], ys[-1] - ys[0]) for xs, ys in cl)
    assert widths[-1] > 2.0                  # the wall (cut into pieces by the legs' shadow)
    near = [c for c in cl if abs(float(np.mean(np.hypot(c[0], c[1]))) - 2.0) < 0.2]
    assert len(near) == 2                    # two legs; the wall seen between them is separate


def test_clusters_front_half_only():
    ranges = raycast([(-2.0, 0.0, 0.1)])     # object behind the robot
    assert clusters_of(ranges) == []


# ------------------------------------------------------------ association
@pytest.mark.parametrize('x,y', [(1.5, 0.0), (2.5, 0.4), (4.0, -0.8), (6.5, 0.5)])
def test_single_person_found(x, y):
    R, p = pose()
    ranges = raycast(legs(x, y), walls=[((8.0, -6.0), (8.0, 6.0))])
    x1, x2 = bbox_for(x, y, R, p)
    res = associate(ranges, x1, x2, R, p)
    assert res is not None
    assert res[0] == pytest.approx(x, abs=0.12)
    assert res[1] == pytest.approx(y, abs=0.12)
    assert res[2] == 2                       # both legs merged


def test_gap_between_legs_does_not_hit_the_wall():
    R, p = pose()
    ranges = raycast(legs(2.0, 0.0, spread=0.15), walls=[((2.6, -3.0), (2.6, 3.0))])
    x1, x2 = bbox_for(2.0, 0.0, R, p)
    res = associate(ranges, x1, x2, R, p)
    assert math.hypot(res[0], res[1]) == pytest.approx(2.0, abs=0.1)


def test_chair_stepping_in_front_is_ignored_while_tracking():
    R, p = pose()
    person = (3.0, 0.2)
    chair = [(1.8, 0.15, 0.03), (1.8, 0.35, 0.03)]       # two chair legs in the bbox
    ranges = raycast(legs(*person) + chair)
    x1, x2 = bbox_for(*person, R, p)
    # the old window takes the chair
    b = LF.bearing_from_bbox(x1, x2, FX, CX)
    d_win = LF.lidar_distance_at(ranges, ANGLE_MIN, ANGLE_INC, b, S.LIDAR_WINDOW_HALF_RAD,
                                 S.LIDAR_PERCENTILE, R_MIN, R_MAX, S.LIDAR_MIN_VALID_BEAMS)
    assert d_win < 2.0
    # the cluster method, with the person's previous position, keeps the person
    res = associate(ranges, x1, x2, R, p, prev=(2.95, 0.2))
    assert math.hypot(res[0] - person[0], res[1] - person[1]) < 0.15


def test_two_people_bbox_picks_its_own():
    R, p = pose()
    left, right = (3.0, 0.7), (3.0, -0.7)
    ranges = raycast(legs(*left) + legs(*right))
    for who in (left, right):
        x1, x2 = bbox_for(*who, R, p)
        res = associate(ranges, x1, x2, R, p)
        assert math.hypot(res[0] - who[0], res[1] - who[1]) < 0.15


def test_nothing_under_bbox_returns_none():
    R, p = pose()
    ranges = raycast(legs(3.0, 1.5))
    x1, x2 = bbox_for(3.0, -1.5, R, p)       # box on the other side
    assert associate(ranges, x1, x2, R, p) is None


def test_wall_alone_is_not_a_person():
    R, p = pose()
    ranges = raycast(walls=[((2.0, -3.0), (2.0, 3.0))])
    x1, x2 = bbox_for(2.0, 0.0, R, p)
    assert associate(ranges, x1, x2, R, p) is None


def test_gate_rejects_a_jump():
    R, p = pose()
    ranges = raycast(legs(3.0, 0.0))
    x1, x2 = bbox_for(3.0, 0.0, R, p)
    assert associate(ranges, x1, x2, R, p, prev=(1.5, 0.0)) is None


def test_head_turned_person_still_found():
    yaw = math.radians(20)
    R, p = pose(yaw=yaw)
    x, y = 3.0 * math.cos(yaw), 3.0 * math.sin(yaw)
    ranges = raycast(legs(x, y))
    x1, x2 = bbox_for(x, y, R, p)
    res = associate(ranges, x1, x2, R, p)
    assert math.hypot(res[0] - x, res[1] - y) < 0.12
