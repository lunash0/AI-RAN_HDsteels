"""DJ 2026-11-27: 3층 1116 기록 선로 순찰·선로 위 추적·문 A/B 인계 시험 (실제 기록 선로·실제 문 구역 좌표).

  python -m pytest test_dj_rail.py -v
"""
import json
import math
import os
import unittest

import s3_coord as S

HERE = os.path.dirname(os.path.abspath(__file__))
RAIL_PTS = json.load(open(os.path.join(HERE, 'rails', 'rail_1116_1127_1522.json'), encoding='utf-8'))['points']
# 11-27 1116 WMC(:8081) 에 그린 실제 문 구역
DOOR_A = [[-34.899, 52.308], [-35.519, 51.015], [-33.512, 50.462], [-33.027, 51.89]]
DOOR_B = [[39.736, 49.284], [39.297, 47.329], [41.761, 46.844], [42.361, 48.738]]
STOP_16 = (-33.75, 53.242, -1.989)          # 문 A 앞 스테이션
# 2층 1124 (test_dj_door 와 같은 실제 값)
AREA_24 = [[1.94, -0.35], [5.74, 1.91], [2.73, 6.02], [-1.7, 3.07]]
DOOR_24 = [[-2.57, 2.41], [-3.5, 1.76], [-2.52, 0.19], [-1.44, 0.76]]
STOP_24 = (-0.407, 2.492, -2.6183)
P = dict(S.DEFAULT_PARAMS)


def rail():
    return S.Rail(RAIL_PTS, [DOOR_A, DOOR_B], P['rail_step_m'], keep_m=P['rail_keep_m'])


class RailGeometry(unittest.TestCase):
    def test_length_and_usable_part_keeps_off_the_doors(self):
        r = rail()
        self.assertAlmostEqual(r.L, 82.0, delta=1.5)
        for q in r.used():
            for d in (DOOR_A, DOOR_B):
                self.assertFalse(S.point_in_poly(q[0], q[1], d))
                self.assertGreaterEqual(S.dist_to_edges(q[0], q[1], d), P['rail_keep_m'] - 1e-6)
        self.assertGreater(r.smax - r.smin, 75.0)

    def test_project_on_and_off(self):
        r = rail()
        x, y = r.at(40.0)
        s, off = r.project(x, y)
        self.assertAlmostEqual(s, 40.0, delta=0.05)
        self.assertLess(off, 0.01)
        t = r.tangent(40.0, 1)
        s2, off2 = r.project(x - 0.5 * math.sin(t), y + 0.5 * math.cos(t))      # 0.5 m to the left
        self.assertAlmostEqual(off2, 0.5, delta=0.05)

    def test_smooth_keeps_close_to_the_recorded_path(self):
        r = rail()
        worst = max(r.project(q[0], q[1])[1] for q in RAIL_PTS)
        self.assertLess(worst, 0.15)


def pose_on(r, s, d=1, turn_deg=0.0):
    x, y = r.at(s)
    return (x, y, S._wrap(r.tangent(s, d) + math.radians(turn_deg)))


class RailTrack(unittest.TestCase):
    """사람을 쫓을 때: 선로 방향(사람 쪽)을 보고 선로 따라 앞뒤로만, 옆·뒤는 제자리 회전."""

    def setUp(self):
        self.r = rail()

    def test_person_ahead_on_the_rail_forward(self):
        pose = pose_on(self.r, 40.0)
        face, fwd, why = S.rail_track(self.r, pose, self.r.at(43.0), P)
        self.assertTrue(fwd, why)
        self.assertLess(abs(face), math.radians(3))

    def test_person_ahead_but_off_to_the_side_30deg_still_faces_the_rail(self):
        pose = pose_on(self.r, 40.0)
        t = pose[2]
        person = (pose[0] + 3 * math.cos(t + math.radians(30)), pose[1] + 3 * math.sin(t + math.radians(30)))
        face, fwd, _ = S.rail_track(self.r, pose, person, P)
        self.assertTrue(fwd)
        self.assertLess(abs(face), math.radians(3))           # keeps the rail heading, not the person's

    def test_person_beside_turn_only(self):
        pose = pose_on(self.r, 40.0)
        t = pose[2]
        person = (pose[0] + 2 * math.cos(t + math.pi / 2), pose[1] + 2 * math.sin(t + math.pi / 2))
        face, fwd, why = S.rail_track(self.r, pose, person, P)
        self.assertFalse(fwd)
        self.assertAlmostEqual(face, math.pi / 2, delta=0.05)  # look at the person (left), no driving
        self.assertIn('turn only', why)

    def test_person_behind_turn_round_then_forward(self):
        pose = pose_on(self.r, 40.0)
        person = self.r.at(36.0)
        face, fwd, _ = S.rail_track(self.r, pose, person, P)
        self.assertFalse(fwd)                                   # first turn round on the spot
        self.assertAlmostEqual(abs(face), math.pi, delta=0.1)
        turned = pose_on(self.r, 40.0, d=-1)                    # now facing back along the rail
        face, fwd, _ = S.rail_track(self.r, turned, person, P)
        self.assertTrue(fwd)
        self.assertLess(abs(face), math.radians(3))

    def test_misaligned_20deg_turns_first(self):
        pose = pose_on(self.r, 40.0, turn_deg=20)
        face, fwd, why = S.rail_track(self.r, pose, self.r.at(44.0), P)
        self.assertFalse(fwd, why)
        self.assertAlmostEqual(face, -math.radians(20), delta=0.03)

    def test_off_the_rail_no_forward(self):
        x, y, t = pose_on(self.r, 40.0)
        pose = (x - 0.4 * math.sin(t), y + 0.4 * math.cos(t), t)
        _, fwd, why = S.rail_track(self.r, pose, self.r.at(44.0), P)
        self.assertFalse(fwd)
        self.assertIn('off the rail', why)

    def test_end_of_the_rail_toward_the_door_no_forward(self):
        r = self.r
        pose = pose_on(r, r.smax, d=1)
        _, fwd, why = S.rail_track(r, pose, r.at(r.L), P)      # person in front, past the usable end (door B side)
        self.assertFalse(fwd)
        _, fwd, _ = S.rail_track(r, pose_on(r, r.smax, d=-1), r.at(r.smax - 4), P)   # back the other way: allowed
        self.assertTrue(fwd)

    def test_no_person_estimate(self):
        face, fwd, _ = S.rail_track(self.r, pose_on(self.r, 40.0), None, P)
        self.assertIsNone(face)
        self.assertFalse(fwd)


class FakeCoord:
    """Just enough of Coordinator for _patrol_rail: the robot drives 0.1 m per tick toward the goal."""
    _patrol_rail = S.Coordinator._patrol_rail
    _rail_goal = S.Coordinator._rail_goal
    _rail_carrot = S.Coordinator._rail_carrot

    def __init__(self, nav=True):
        self.brain = S.Brain(['1116'], {})
        self.nav_enabled = nav
        self.events = []
        self.goals = []

    def _event(self, k, d):
        self.events.append((k, d))

    def _goal(self, r, x, y, yaw, why, now):
        r.nav_goal, r.nav_goal_t = (x, y, yaw), now
        self.goals.append((x, y, yaw))

    def _nav_busy(self, r):
        g = r.nav_goal
        return g is not None and math.hypot(g[0] - r._pose[0], g[1] - r._pose[1]) > 0.06


class Robot:
    def __init__(self, r, pose):
        self.rail, self._pose = r, pose
        self.route_i, self.route_dir, self.prog, self.nav_goal, self.nav_goal_t = None, 1, None, None, 0.0
        self.name = '1116'


class RailPatrol(unittest.TestCase):
    def drive(self, start_s, start_dir, secs, step=0.1):
        r = rail()
        c = FakeCoord()
        rb = Robot(r, pose_on(r, start_s, start_dir))
        t, track = 0.0, []
        for _ in range(int(secs / 0.2)):
            t += 0.2
            c._patrol_rail(rb, rb._pose, t)
            g = rb.nav_goal
            x, y, yaw = rb._pose
            d = math.hypot(g[0] - x, g[1] - y)
            if d > 0.06:
                k = min(1.0, step / d)
                rb._pose = (x + k * (g[0] - x), y + k * (g[1] - y), math.atan2(g[1] - y, g[0] - x))
            track.append(r.project(rb._pose[0], rb._pose[1]))
        return r, c, rb, track

    def test_back_and_forth_between_the_ends(self):
        r, c, rb, track = self.drive(10.0, 1, 2 * 82 / 0.5 + 60)
        turns = [d for k, d in c.events if k == 'patrol' and 'back the other way' in d]
        self.assertGreaterEqual(len(turns), 2)                 # reached both ends at least once
        ss = [s for s, _ in track]
        self.assertGreaterEqual(max(ss), r.smax - P['rail_end_m'] - 0.05)
        self.assertLessEqual(min(ss), r.smin + P['rail_end_m'] + 0.05)
        self.assertLess(max(off for _, off in track), 0.15)    # never leaves the rail
        for g in c.goals:                                      # every goal on the usable rail
            s, off = r.project(g[0], g[1])
            self.assertLess(off, 0.02)
            self.assertTrue(r.smin - 0.01 <= s <= r.smax + 0.01)

    def test_join_facing_backwards_goes_that_way(self):
        r, c, rb, track = self.drive(40.0, -1, 4)
        self.assertEqual(rb.route_dir, -1)
        self.assertLess(track[-1][0], 40.0)

    def test_join_at_door_a_end_goes_inward(self):
        r = rail()
        r_, c, rb, track = self.drive(r.smin, -1, 4)
        self.assertEqual(rb.route_dir, 1)
        self.assertGreater(track[-1][0], r.smin)

    def test_rehearsal_goal_walks_and_turns(self):
        r = rail()
        c = FakeCoord(nav=False)
        rb = Robot(r, pose_on(r, r.smax - 1.0))
        t = 0.0
        for _ in range(60):
            t += 2.0
            c._patrol_rail(rb, rb._pose, t)
        self.assertEqual(rb.route_dir, -1)


def v16(pose, seen=(), locked=None, available=True):
    return {'available': available, 'why': '', 'locked': locked is not None, 'area': None, 'door': DOOR_A,
            'doors': [DOOR_A, DOOR_B], 'door_stop': STOP_16, 'rail': True, 'pose': pose, 'arrived': False,
            'locked_map': locked, 'seen_map': list(seen)}


def v24(seen=(), locked=None):
    return {'available': True, 'why': '', 'locked': locked is not None, 'area': AREA_24, 'door': DOOR_24,
            'door_stop': STOP_24, 'pose': (3.0, 2.0, 0.0), 'arrived': False, 'locked_map': locked, 'seen_map': list(seen)}


class Sim:
    def __init__(self):
        self.events = []
        self.b = S.Brain(['1124', '1116'], {}, log=lambda k, d: self.events.append((k, d)))
        self.b.running = True
        self.t = 1000.0
        self.r = rail()

    def run(self, secs, s16=(), lk16=None, s24=(), lk24=None):
        for _ in range(int(round(secs / 0.2))):
            self.t += 0.2
            self.b.step(self.t, {'1124': v24(s24, lk24), '1116': v16(pose_on(self.r, 40.0), s16, lk16)})


class RailFloorHandover(unittest.TestCase):
    """3층: 영역 없음 -- 문 A·B 구역 밖이면 어디든 자기 층. 문 A 든 B 든 들어가면 1124 에 인계."""

    def test_person_anywhere_on_the_floor_is_tracked(self):
        s = Sim()
        far = (0.0, 80.0)                                       # not on the rail, not in a door -> still the 3rd floor
        s.run(0.4, s16=[far], lk16=far)
        self.assertEqual(s.b.modes['1116'], 'track')

    def test_person_in_a_door_is_not_a_first_sighting(self):
        s = Sim()
        c = tuple(sum(q[i] for q in DOOR_A) / 4 for i in (0, 1))
        s.run(0.6, s16=[c], lk16=c)
        self.assertEqual(s.b.modes['1116'], 'patrol')

    def _handover_through(self, door):
        s = Sim()
        p = s.r.at(40.0)
        s.run(0.6, s16=[p], lk16=p)
        self.assertEqual(s.b.modes['1116'], 'track')
        c = tuple(sum(q[i] for q in door) / 4 for i in (0, 1))
        s.run(1.4, s16=[c], lk16=c)
        self.assertEqual(s.b.modes, {'1116': 'patrol', '1124': 'go_door'})
        self.assertIn('handoff', [k for k, _ in s.events])

    def test_handover_through_door_a(self):
        self._handover_through(DOOR_A)

    def test_handover_through_door_b(self):
        self._handover_through(DOOR_B)

    def test_lost_near_door_b(self):
        s = Sim()
        p = s.r.at(40.0)
        s.run(0.6, s16=[p], lk16=p)
        near_b = (40.5, 46.2)                                   # 0.7 m from door B, outside it
        s.run(0.6, s16=[near_b], lk16=near_b)
        s.run(2.4)                                              # gone for 2 s
        self.assertEqual(s.b.modes['1124'], 'go_door')

    def test_reclaim_anywhere_on_3f_outside_doors(self):
        s = Sim()
        p = s.r.at(40.0)
        s.run(0.6, s16=[p], lk16=p)
        c = tuple(sum(q[i] for q in DOOR_B) / 4 for i in (0, 1))
        s.run(1.4, s16=[c], lk16=c)
        back = s.r.at(70.0)
        s.run(0.4, s16=[back], lk16=back)
        self.assertEqual(s.b.modes['1116'], 'track')
        self.assertIn('handoff_fail', [k for k, _ in s.events])

    def test_2f_to_3f_receiver_tracks_anywhere(self):
        s = Sim()
        s.run(0.6, s24=[(2.5, 2.5)], lk24=(2.5, 2.5))
        s.run(1.4, s24=[(-2.5, 1.3)], lk24=(-2.5, 1.3))        # 1124 door
        self.assertEqual(s.b.modes['1116'], 'go_door')
        p = s.r.at(5.0)
        s.run(0.4, s16=[p], lk16=p)
        self.assertEqual(s.b.modes['1116'], 'track')
        self.assertIn('handoff_ok', [k for k, _ in s.events])


if __name__ == '__main__':
    unittest.main()
