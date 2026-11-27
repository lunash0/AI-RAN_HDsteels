"""DJ 2026-11-27: 당진 층간 문 인계 규칙 시험 (docs/DJ-S3_결정사항.md). 판교 테스트 파일은 그대로 둔다.

  python3 -m unittest test_dj_door -v
지도는 로봇마다 따로: 1124 (2층), 1116 (3층). 같은 좌표 숫자라도 서로 다른 지도.
"""
import math
import unittest

import s3_coord as S

# 2층 1124: 11-27 WMC 에 그린 실제 값
AREA_24 = [[1.94, -0.35], [5.74, 1.91], [2.73, 6.02], [-1.7, 3.07]]
DOOR_24 = [[-2.57, 2.41], [-3.5, 1.76], [-2.52, 0.19], [-1.44, 0.76]]
STOP_24 = (-0.407, 2.492, -2.6183)
# 3층 1116: 가짜 값 (아직 안 그림) -- 일부러 2층과 숫자가 겹치게
AREA_16 = [[0.0, 0.0], [6.0, 0.0], [6.0, 6.0], [0.0, 6.0]]
DOOR_16 = [[-1.5, 2.0], [0.0, 2.0], [0.0, 3.0], [-1.5, 3.0]]
STOP_16 = (1.5, 2.5, math.pi)

IN_24 = (2.5, 2.5)          # 1124 영역 안
DOOR_IN_24 = (-2.5, 1.3)    # 1124 문 구역 안
NEAR_DOOR_24 = (-1.0, 1.6)  # 1124 문 구역 1.5 m 안 (영역 밖)
IN_16 = (3.0, 3.0)


def view(area, door, stop, pose, seen=(), locked=None, available=True, arrived=False):
    return {'available': available, 'why': '' if available else 'x', 'locked': locked is not None,
            'area': area, 'door': door, 'door_stop': stop, 'pose': pose, 'arrived': arrived,
            'locked_map': locked, 'seen_map': list(seen)}


class Sim:
    """Steps the Brain at 0.2 s like the coordinator."""

    def __init__(self, **params):
        self.events = []
        self.b = S.Brain(['1124', '1116'], params, log=lambda k, d: self.events.append((k, d)))
        self.b.running = True
        self.t = 1000.0
        self.pose = {'1124': (3.0, 2.0, 0.0), '1116': (3.0, 1.0, 0.0)}
        self.arrived = {'1124': False, '1116': False}

    def views(self, s24=(), s16=(), lk24=None, lk16=None, av24=True, av16=True):
        return {'1124': view(AREA_24, DOOR_24, STOP_24, self.pose['1124'], s24, lk24, av24, self.arrived['1124']),
                '1116': view(AREA_16, DOOR_16, STOP_16, self.pose['1116'], s16, lk16, av16, self.arrived['1116'])}

    def run(self, secs, **kw):
        for _ in range(int(round(secs / 0.2))):
            self.t += 0.2
            self.b.step(self.t, self.views(**kw))

    def kinds(self):
        return [k for k, _ in self.events]


class FirstSighting(unittest.TestCase):
    def test_patrol_then_track_in_own_area(self):
        s = Sim()
        s.run(0.4)
        self.assertEqual(s.b.modes, {'1124': 'patrol', '1116': 'patrol'})
        s.run(0.2, s24=[IN_24])
        self.assertEqual(s.b.owner, '1124')
        self.assertEqual(s.b.modes, {'1124': 'track', '1116': 'patrol'})

    def test_person_outside_own_area_is_not_assigned(self):
        s = Sim()
        s.run(1.0, s24=[NEAR_DOOR_24])            # 문 근처지만 영역 밖 -> 처음 발견으로 안 침
        self.assertIsNone(s.b.owner)

    def test_floors_never_mix(self):
        # 1116 지도의 (3,3) 은 1124 영역 숫자 범위와도 겹치지만, 1116 이 본 것이므로 1116 만 담당
        s = Sim()
        s.run(0.2, s16=[IN_16])
        self.assertEqual(s.b.owner, '1116')
        self.assertEqual(s.b.modes['1124'], 'patrol')


class DoorHandover(unittest.TestCase):
    def start_tracking_24(self, s):
        s.run(0.2, s24=[IN_24], lk24=IN_24)
        self.assertEqual(s.b.modes['1124'], 'track')

    def test_in_door_area_one_second(self):
        s = Sim()
        self.start_tracking_24(s)
        s.run(0.8, s24=[DOOR_IN_24], lk24=DOOR_IN_24)
        self.assertEqual(s.b.handoffs, 0, 'not before 1 s')
        s.run(0.6, s24=[DOOR_IN_24], lk24=DOOR_IN_24)
        self.assertEqual(s.b.handoffs, 1)
        self.assertEqual(s.b.modes, {'1124': 'patrol', '1116': 'go_door'})
        self.assertEqual(s.b.owner, '1116')
        self.assertIn('S3-ACQUIRE #1', s.b.tags['1116'])

    def test_lost_near_door_two_seconds(self):
        s = Sim()
        self.start_tracking_24(s)
        s.run(0.4, s24=[NEAR_DOOR_24], lk24=NEAR_DOOR_24)   # 문 근처에서 보이다가
        s.run(1.6)                                          # 1.6 s 안 보임 -> 아직
        self.assertEqual(s.b.handoffs, 0)
        s.run(0.6)                                          # 2 s 넘음 -> 인계
        self.assertEqual(s.b.handoffs, 1)
        self.assertEqual(s.b.modes['1116'], 'go_door')

    def test_lost_far_from_door_is_not_a_handover(self):
        s = Sim()
        self.start_tracking_24(s)
        s.run(9.0, s24=[IN_24], lk24=IN_24)                 # track_grace 지나게
        s.run(5.0)                                          # 영역 가운데서 놓침 -> 판교처럼 해제만
        self.assertEqual(s.b.handoffs, 0)
        self.assertIsNone(s.b.owner)
        self.assertEqual(s.b.modes['1124'], 'patrol')

    def test_short_visit_to_door_area_then_back(self):
        # 문 구역에 0.6 s 들어갔다가 다시 안쪽으로 -> 인계 없음, 계속 추적
        s = Sim()
        self.start_tracking_24(s)
        s.run(0.6, s24=[DOOR_IN_24], lk24=DOOR_IN_24)
        s.run(2.0, s24=[IN_24], lk24=IN_24)
        self.assertEqual(s.b.handoffs, 0)
        self.assertEqual(s.b.modes['1124'], 'track')

    def test_no_door_drawn_no_handover(self):
        s = Sim()
        s.b.step(s.t, {'1124': view(AREA_24, None, None, s.pose['1124'], [IN_24], IN_24),
                       '1116': view(AREA_16, DOOR_16, STOP_16, s.pose['1116'])})
        for _ in range(10):
            s.t += 0.2
            s.b.step(s.t, {'1124': view(AREA_24, None, None, s.pose['1124'], [DOOR_IN_24], DOOR_IN_24),
                           '1116': view(AREA_16, DOOR_16, STOP_16, s.pose['1116'])})
        self.assertEqual(s.b.handoffs, 0)


class ReceiverNotReady(unittest.TestCase):
    """판교처럼: 받는 로봇이 못 받으면 인계하지 않고 시도로 세지 않는다."""

    def test_receiver_unavailable(self):
        s = Sim()
        s.run(0.2, s24=[IN_24], lk24=IN_24, av16=False)
        s.run(1.6, s24=[DOOR_IN_24], lk24=DOOR_IN_24, av16=False)
        self.assertEqual(s.b.handoffs, 0)
        self.assertEqual(s.b.owner, '1124')
        self.assertIn('handoff_blocked', s.kinds())

    def test_receiver_without_door_station(self):
        s = Sim()
        s.b.step(s.t, {'1124': view(AREA_24, DOOR_24, STOP_24, s.pose['1124'], [IN_24], IN_24),
                       '1116': view(AREA_16, DOOR_16, None, s.pose['1116'])})
        for _ in range(10):
            s.t += 0.2
            s.b.step(s.t, {'1124': view(AREA_24, DOOR_24, STOP_24, s.pose['1124'], [DOOR_IN_24], DOOR_IN_24),
                           '1116': view(AREA_16, DOOR_16, None, s.pose['1116'])})
        self.assertEqual(s.b.handoffs, 0)
        self.assertIn('handoff_blocked', s.kinds())

    def test_blocked_then_receiver_ready_hands_over(self):
        s = Sim()
        s.run(0.2, s24=[IN_24], lk24=IN_24, av16=False)
        s.run(1.6, s24=[DOOR_IN_24], lk24=DOOR_IN_24, av16=False)
        self.assertEqual(s.b.handoffs, 0)
        s.run(3.2, s24=[DOOR_IN_24], lk24=DOOR_IN_24)     # 1116 이 3 s 정상 -> 순찰 -> 받을 수 있음
        self.assertEqual(s.b.handoffs, 1)
        self.assertEqual(s.b.modes['1116'], 'go_door')


class Receiver(unittest.TestCase):
    def handover(self, s):
        s.run(0.2, s24=[IN_24], lk24=IN_24)
        s.run(1.4, s24=[DOOR_IN_24], lk24=DOOR_IN_24)
        self.assertEqual(s.b.modes['1116'], 'go_door')

    def test_arrive_wait_then_person_comes(self):
        s = Sim()
        self.handover(s)
        s.run(10.0)                                         # 이동 중 (도착 전 10 s 는 대기 시간에 안 셈)
        self.assertEqual(s.b.modes['1116'], 'go_door')
        s.pose['1116'] = (STOP_16[0] + 0.2, STOP_16[1], STOP_16[2])
        s.run(0.2)
        self.assertEqual(s.b.modes['1116'], 'wait_door')
        s.run(15.0)                                         # 도착 후 15 s (계단 실측)
        self.assertEqual(s.b.modes['1116'], 'wait_door')
        s.run(0.2, s16=[(0.5, 2.5)])                        # 문 쪽에서 들어온 사람
        self.assertEqual(s.b.modes['1116'], 'track')
        self.assertEqual(s.b.handoffs_ok, 1)
        self.assertIn('S3-TRACK #1', s.b.tags['1116'])

    def test_sees_person_while_going(self):
        s = Sim()
        self.handover(s)
        s.run(3.0)
        s.run(0.2, s16=[(1.0, 2.6)])                        # 이동 중에 봄 -> 바로 추적 = 성공
        self.assertEqual(s.b.modes['1116'], 'track')
        self.assertEqual(s.b.handoffs_ok, 1)

    def test_wait_timeout_20s(self):
        s = Sim()
        self.handover(s)
        s.arrived['1116'] = True                            # Nav2 succeeded at the station
        s.run(0.2)
        self.assertEqual(s.b.modes['1116'], 'wait_door')
        s.run(19.6)
        self.assertEqual(s.b.modes['1116'], 'wait_door')
        s.run(0.6)
        self.assertEqual(s.b.modes['1116'], 'patrol')
        self.assertEqual(s.b.handoffs_ok, 0)
        self.assertIn('S3-FAIL #1', s.b.tags['1116'])
        self.assertIn('handoff_fail', s.kinds())

    def test_go_timeout_90s(self):
        s = Sim()
        self.handover(s)
        s.run(89.6)
        self.assertEqual(s.b.modes['1116'], 'go_door')
        s.run(0.8)
        self.assertEqual(s.b.modes['1116'], 'patrol')
        self.assertTrue(any('did not reach the door' in d for k, d in s.events if k == 'handoff_fail'))

    def test_person_far_away_on_receiver_floor_is_ignored_while_going(self):
        # 받은 로봇이 문앞 가는 중, 자기 영역 밖·문에서도 먼 곳의 사람(창 너머 등)은 무시
        s = Sim()
        self.handover(s)
        s.run(1.0, s16=[(20.0, 20.0)])
        self.assertEqual(s.b.modes['1116'], 'go_door')

    def test_person_came_back_to_sender_floor(self):
        s = Sim()
        self.handover(s)
        s.run(2.0)
        s.run(0.2, s24=[IN_24])                             # 넘긴 1124 가 자기 영역에서 다시 봄
        self.assertEqual(s.b.owner, '1124')
        self.assertEqual(s.b.modes, {'1124': 'track', '1116': 'patrol'})
        self.assertEqual(s.b.handoffs_ok, 0)
        self.assertTrue(any('came back' in d for k, d in s.events if k == 'handoff_fail'))

    def test_sender_sees_person_still_in_door_area_does_not_reclaim(self):
        # 인계 직후 넘긴 로봇이 문 구역(영역 밖)의 사람을 계속 봐도 되찾지 않음
        s = Sim()
        self.handover(s)
        s.run(1.0, s24=[DOOR_IN_24])
        self.assertEqual(s.b.owner, '1116')
        self.assertEqual(s.b.modes['1116'], 'go_door')

    def test_receiver_hold_then_recovers_and_tracks_counts_success(self):
        s = Sim()
        self.handover(s)
        s.run(1.0, av16=False)
        self.assertEqual(s.b.modes['1116'], 'hold')
        s.run(3.2)                                          # hold_recover_s -> patrol
        self.assertEqual(s.b.modes['1116'], 'patrol')
        s.run(0.2, s16=[IN_16])                             # 처음 발견 규칙으로 추적 -> 같은 로봇이라 성공
        self.assertEqual(s.b.modes['1116'], 'track')
        self.assertEqual(s.b.handoffs_ok, 1)

    def test_reverse_direction_3f_to_2f(self):
        s = Sim()
        s.run(0.2, s16=[IN_16], lk16=IN_16)
        s.run(1.4, s16=[(-0.7, 2.5)], lk16=(-0.7, 2.5))    # 1116 문 구역 안
        self.assertEqual(s.b.modes, {'1124': 'go_door', '1116': 'patrol'})
        s.pose['1124'] = STOP_24
        s.run(0.2)
        self.assertEqual(s.b.modes['1124'], 'wait_door')
        s.run(5.0)
        s.run(0.2, s24=[NEAR_DOOR_24])                      # 2층 문 근처로 들어옴
        self.assertEqual(s.b.modes['1124'], 'track')
        self.assertEqual(s.b.handoffs_ok, 1)

    def test_stop_ends_pending_handover(self):
        s = Sim()
        self.handover(s)
        s.b.running = False
        s.run(0.2)
        self.assertEqual(s.b.modes, {'1124': 'idle', '1116': 'idle'})
        self.assertIn('S3-FAIL #1', s.b.tags['1116'])


class DoorLimit(unittest.TestCase):
    P = dict(S.DEFAULT_PARAMS)

    def test_at_station_blocked(self):
        self.assertTrue(S.door_no_forward((STOP_24[0] + 0.2, STOP_24[1], 0.0), DOOR_24, STOP_24, self.P))

    def test_far_inside_area_free(self):
        self.assertFalse(S.door_no_forward((2.5, 2.5, math.pi), DOOR_24, STOP_24, self.P))

    def test_closer_than_station_facing_door_blocked(self):
        # 문앞보다 문에 가깝고 문 쪽을 봄 -> 전진 금지
        pose = (-1.2, 1.9, math.atan2(1.3 - 1.9, -2.5 + 1.2))
        self.assertTrue(S.door_no_forward(pose, DOOR_24, STOP_24, self.P))

    def test_closer_than_station_facing_away_free(self):
        # 같은 자리라도 문 반대쪽(영역 안쪽)을 보면 전진 허용 -> 사람이 돌아오면 다시 따라감
        pose = (-1.2, 1.9, math.atan2(2.5 - 1.9, 2.5 + 1.2))
        self.assertFalse(S.door_no_forward(pose, DOOR_24, STOP_24, self.P))

    def test_no_door_free(self):
        self.assertFalse(S.door_no_forward((0.0, 0.0, 0.0), None, None, self.P))


class Names(unittest.TestCase):
    def test_pick_station(self):
        st = [{'name': 'S3 1124 문앞 ', 'x': -0.4, 'y': 2.5, 'yaw': -2.6}, {'name': 'other', 'x': 0, 'y': 0}]
        self.assertEqual(S.pick_station(st, 'S3 1124 문앞'), (-0.4, 2.5, -2.6))
        self.assertIsNone(S.pick_station(st, 'S3 1116 문앞'))

    def test_door_zone_not_confused_with_area(self):
        zones = [{'name': 'S3 1124 영역', 'points': AREA_24}, {'name': 'S3 1124 문', 'points': DOOR_24}]
        self.assertEqual(S.pick_area(zones, 'S3 1124 영역')[0]['points'], AREA_24)
        self.assertEqual(S.pick_area(zones, 'S3 1124 문')[0]['points'], DOOR_24)


if __name__ == '__main__':
    unittest.main()
