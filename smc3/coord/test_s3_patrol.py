"""10-19: smooth patrol loop + pose gating (pure / offline)."""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s3_coord as C  # noqa: E402

A1091 = [[7.494, -5.3], [8.344, 0.44], [17.06, -0.676], [16.369, -6.309]]   # today's real area
A1116 = [[8.193, 0.401], [7.512, -5.206], [4.106, -4.839], [5.049, 0.505]]


def turns(route, step_ahead):
    """Heading change between a point and the point `step_ahead` further on (what Nav2 sees per re-goal)."""
    n, out = len(route), []
    for i in range(n):
        a = C.route_tangent(route, i, 1)
        b = C.route_tangent(route, i + step_ahead, 1)
        out.append(abs(math.degrees(math.atan2(math.sin(b - a), math.cos(b - a)))))
    return out


def test_route_inside_closed_and_dense():
    for poly in (A1091, A1116):
        r = C.patrol_route(poly, 0.55, 4, 0.25)
        assert len(r) > 20
        assert all(C.point_in_poly(x, y, poly) for x, y in r)
        gaps = [math.dist(r[i], r[(i + 1) % len(r)]) for i in range(len(r))]
        assert max(gaps) < 0.6, max(gaps)


def chord(route, k):
    """Worst angle between the travel heading and the straight line to the point k steps ahead (the carrot)."""
    n, worst = len(route), 0.0
    for i in range(n):
        t = C.route_tangent(route, i, 1)
        a, b = route[i], route[(i + k) % n]
        c = math.atan2(b[1] - a[1], b[0] - a[0])
        worst = max(worst, abs(math.degrees(math.atan2(math.sin(c - t), math.cos(c - t)))))
    return worst


def test_carrot_angle_below_rotate_in_place_threshold():
    # RPP rotates on the spot above 45 deg; carrot 1.0 m ahead = 4 points (measured 10-19: 14 / 34 deg)
    for poly in (A1091, A1116):
        r = C.patrol_route(poly, 0.55, 4, 0.25)
        assert chord(r, 4) < 40.0, chord(r, 4)
        assert min(C.dist_to_edges(x, y, poly) for x, y in r) >= 0.55


def test_entry_direction_follows_robot_heading():
    r = C.patrol_route(A1091, 0.55, 4, 0.25)
    i, d = C.route_entry(r, (r[0][0], r[0][1], C.route_tangent(r, 0, 1)))
    assert d == 1
    i, d = C.route_entry(r, (r[0][0], r[0][1], C.route_tangent(r, 0, 1) + math.pi))
    assert d == -1


def test_route_nearest_window_wraps():
    r = C.patrol_route(A1116, 0.55, 4, 0.25)
    j = C.route_nearest(r, r[1][0], r[1][1], len(r) - 1, 3)
    assert j == 1


class FakeNav:
    def __init__(self):
        self.goals, self.busy_ = [], True
        self.state, self.error = 'idle', ''

    def ready(self):
        return True

    def busy(self):
        return self.busy_

    def goal(self, x, y, yaw):
        self.goals.append((x, y, yaw))
        return True

    def cancel(self):
        pass


def make_coord():
    cfg = {'robots': {'1091': {'wmc': 'http://x', 'zone': 'S3 1091 영역'}}, 'params': {}}
    import tempfile
    c = C.Coordinator(cfg, tempfile.mkdtemp())
    r = c.robots['1091']
    c.navs['1091'] = FakeNav()
    c.nav_enabled = True
    r.area = A1091
    r.state = {'pose': None, 'loc': 0.9, 'stack': 'nav', 'nav_ready': True}
    return c, r


def test_patrol_carrot_moves_with_robot_and_never_backwards():
    c, r = make_coord()
    nav = c.navs['1091']
    route = C.patrol_route(A1091, 0.55, 4, 0.25)
    t = 0.0
    # robot drives along the loop, 0.25 m per 0.5 s
    i0, _ = C.route_entry(route, (route[0][0], route[0][1], C.route_tangent(route, 0, 1)))
    for k in range(80):
        p = route[(i0 + k // 2) % len(route)]
        r.state['pose'] = [p[0], p[1], C.route_tangent(route, (i0 + k // 2) % len(route), 1)]
        c._patrol(r, tuple(r.state['pose']), t)
        t += 0.5
    assert 10 <= len(nav.goals) <= 45, len(nav.goals)
    idx = [C.route_nearest(route, g[0], g[1]) for g in nav.goals]
    steps = [((b - a) % len(route)) for a, b in zip(idx, idx[1:])]
    assert all(s < len(route) // 2 for s in steps), steps        # always forward


def test_patrol_stall_skips_ahead():
    c, r = make_coord()
    nav = c.navs['1091']
    route = C.patrol_route(A1091, 0.55, 4, 0.25)
    pose = (route[0][0], route[0][1], C.route_tangent(route, 0, 1))
    r.state['pose'] = list(pose)
    t = 0.0
    while t < 9.5:
        c._patrol(r, pose, t)
        t += 0.5
    assert any(e['event'] == 'patrol' and 'no progress' in e['detail'] for e in c.events)


def test_pose_gating_drops_sightings_while_pivots_move():
    c, r = make_coord()
    import time as T
    r.state['pose'] = [10.0, -2.0, 0.0]
    r.report_t = T.time()
    base = {'robot': '1091', 'locked': True, 'target_xy': [2.0, 0.0], 'persons': [[2.0, 0.0, 0.9]]}
    r.report = dict(base, pivot_quiet_s=0.3, wz=0.0)          # 10-19: pivot motion alone no longer drops
    v = c._views(T.time())['1091']
    assert v['available'] and v['locked'] and v['locked_map'] is not None
    r.report = dict(base, pivot_quiet_s=2.0, wz=0.6)          # fast in-place turn: dropped
    v = c._views(T.time())['1091']
    assert v['locked_map'] is None and v['seen_map'] == [] and v['locked']
    assert c.snapshot()['robots']['1091']['seen_live']          # still drawn on the page
    r.report = dict(base, pivot_quiet_s=2.0, wz=0.05)
    v = c._views(T.time())['1091']
    assert v['locked_map'] is not None and abs(v['locked_map'][0] - 12.0) < 1e-6
    r.report = dict(base)                         # old base_scanner without the fields: still works
    assert c._views(T.time())['1091']['locked_map'] is not None


if __name__ == '__main__':
    n = 0
    for k, f in sorted(globals().items()):
        if k.startswith('test_') and callable(f):
            f()
            n += 1
            print('ok', k)
    print(f'{n} passed')
