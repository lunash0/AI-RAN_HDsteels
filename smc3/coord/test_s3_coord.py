"""Tests for the scenario-3 decision logic (no network). Run: python3 test_s3_coord.py"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s3_coord as C  # noqa: E402

A1091 = [[0, 0], [5, 0], [5, 4], [0, 4]]          # left half
A1116 = [[5, 0], [10, 0], [10, 4], [5, 4]]        # right half


def view(avail=True, area=None, locked=None, seen=(), locked_flag=None, why='', pose=None):
    return {'available': avail, 'area': area, 'locked_map': locked, 'seen_map': list(seen),
            'locked': bool(locked is not None) if locked_flag is None else locked_flag,
            'why': why or ('' if avail else 'test: unavailable'), 'pose': pose}


def make():
    ev = []
    b = C.Brain(['1091', '1116'], {}, lambda k, d: ev.append((k, d)))
    b.running = True
    return b, ev


def run(b, t0, t1, fn, dt=0.2):
    t = t0
    while t <= t1 + 1e-9:
        b.step(t, fn(t))
        t += dt
    return t


def test_geometry():
    assert C.point_in_poly(1, 1, A1091) and not C.point_in_poly(6, 1, A1091)
    assert abs(C.depth_inside(4.5, 2, A1091) - 0.5) < 1e-9
    assert C.depth_inside(5.5, 2, A1091) < 0
    pose = (2.0, 1.0, math.pi / 2)
    mx, my = C.base_to_map(pose, 1.0, 0.0)
    assert abs(mx - 2.0) < 1e-9 and abs(my - 2.0) < 1e-9
    bx, by = C.map_to_base(pose, mx, my)
    assert abs(bx - 1.0) < 1e-9 and abs(by) < 1e-9
    pts = C.patrol_points(A1091, 0.55)
    assert len(pts) == 4 and all(C.point_in_poly(x, y, A1091) for x, y in pts)


def test_not_running_is_idle():
    b, _ = make()
    b.running = False
    b.step(0, {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.modes == {'1091': 'idle', '1116': 'idle'} and b.owner is None


def test_start_patrol_then_own_area_person_tracked():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.modes == {'1091': 'patrol', '1116': 'patrol'}
    b.step(0.2, {'1091': view(area=A1091, seen=[(2, 2)]), '1116': view(area=A1116)})
    assert b.owner == '1091' and b.modes['1091'] == 'track' and b.modes['1116'] == 'patrol'


def test_person_seen_by_other_robot_goes_to_owner_as_acquire():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091, seen=[(7, 2)]), '1116': view(area=A1116)})
    assert b.owner == '1116' and b.modes['1116'] == 'acquire' and b.modes['1091'] == 'patrol'
    # 10-20: seeing the person from far away is not enough -- it must arrive first
    b.step(0.2, {'1091': view(area=A1091), '1116': view(area=A1116, seen=[(7.3, 2.1)], pose=(9.8, 0.5, 0))})
    assert b.modes['1116'] == 'acquire'
    # arrived (within acquire_arrive_m) and sees the person near the estimate -> track
    b.step(0.4, {'1091': view(area=A1091), '1116': view(area=A1116, seen=[(7.3, 2.1)], pose=(8.5, 2.0, 0))})
    assert b.modes['1116'] == 'track'


def test_handoff_ping_pong():
    b, ev = make()
    pos = {'x': 2.0}
    t_now = {'t': 0.0}

    def rpose(n):
        # 10-20: an acquiring robot drives to the hand-over point; 1 s after acquire starts it is there
        if b.modes[n] == 'acquire' and t_now['t'] - b.mode_since[n] >= 1.0:
            return (pos['x'] + (1.0 if n == '1116' else -1.0), 2.0, 0.0)
        return (0.5, 2.0, 0.0) if n == '1091' else (9.5, 2.0, 0.0)

    def views(t):
        t_now['t'] = t
        return {'1091': view(area=A1091, locked=(pos['x'], 2) if b.owner == '1091' and b.modes['1091'] == 'track' else None,
                             pose=rpose('1091')),
                '1116': view(area=A1116, locked=(pos['x'], 2) if b.owner == '1116' and b.modes['1116'] == 'track' else None,
                             seen=[(pos['x'], 2)] if pos['x'] > 5 else [], pose=rpose('1116'))}
    b.step(0, {'1091': view(area=A1091, seen=[(2, 2)]), '1116': view(area=A1116)})
    assert b.owner == '1091'
    t = 0.2
    for _ in range(3):                         # three round trips
        # walk right across the boundary
        while pos['x'] < 6.5:
            pos['x'] += 0.1
            b.step(t, views(t)); t += 0.2
        t = run(b, t, t + 3.0, views)
        assert b.owner == '1116' and b.modes['1116'] == 'track' and b.modes['1091'] == 'patrol', b.modes
        # walk back left
        while pos['x'] > 3.5:
            pos['x'] -= 0.1
            b.step(t, views(t)); t += 0.2
        t = run(b, t, t + 3.0, views)
        assert b.owner == '1091' and b.modes['1091'] == 'acquire' and b.modes['1116'] == 'patrol', b.modes
        # 1091 has arrived -- give it a sighting -> track
        b.step(t, {'1091': view(area=A1091, seen=[(pos['x'], 2)], pose=(pos['x'] - 1.0, 2.0, 0)),
                   '1116': view(area=A1116, pose=(9.5, 2.0, 0))}); t += 0.2
        assert b.modes['1091'] == 'track'
    assert b.handoffs == 6
    assert b.handoffs_ok == 6 and b.ho_pending is None   # 11-08: every handover ended in track
    assert b.tags['1116'] == ['S3-ACQUIRE #1', 'S3-TRACK #1', 'S3-ACQUIRE #3', 'S3-TRACK #3',
                              'S3-ACQUIRE #5', 'S3-TRACK #5'], b.tags   # 11-08 Wireshark phrases
    assert b.tags['1091'] == ['S3-ACQUIRE #2', 'S3-TRACK #2', 'S3-ACQUIRE #4', 'S3-TRACK #4',
                              'S3-ACQUIRE #6', 'S3-TRACK #6'], b.tags


def test_no_handoff_inside_margin():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091, seen=[(4.9, 2)]), '1116': view(area=A1116)})
    # person 0.2 m into 1116 area (margin 0.3) for a long time -> no handoff
    run(b, 0.2, 5.0, lambda t: {'1091': view(area=A1091, locked=(5.2, 2)), '1116': view(area=A1116)})
    assert b.owner == '1091'


def test_handoff_needs_hold_time():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091, seen=[(4, 2)]), '1116': view(area=A1116)})
    b.step(0.2, {'1091': view(area=A1091, locked=(6, 2)), '1116': view(area=A1116)})
    assert b.owner == '1091'                    # 0.0 s across
    b.step(0.4, {'1091': view(area=A1091, locked=(4, 2)), '1116': view(area=A1116)})   # back
    b.step(1.2, {'1091': view(area=A1091, locked=(4, 2)), '1116': view(area=A1116)})
    assert b.owner == '1091'


def test_lost_person_releases_to_patrol():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091, seen=[(2, 2)]), '1116': view(area=A1116)})
    run(b, 0.2, 2.0, lambda t: {'1091': view(area=A1091, locked=(2, 2)), '1116': view(area=A1116)})
    run(b, 2.2, 15.0, lambda t: {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.owner is None and b.modes == {'1091': 'patrol', '1116': 'patrol'}


def test_acquire_timeout():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091, seen=[(7, 2)]), '1116': view(area=A1116)})
    assert b.modes['1116'] == 'acquire'
    run(b, 0.2, 31.0, lambda t: {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.owner is None and b.modes['1116'] == 'patrol'


def test_unavailable_robot_not_assigned():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091), '1116': view(avail=False, area=A1116)})
    b.step(0.2, {'1091': view(area=A1091, seen=[(7, 2)]), '1116': view(avail=False, area=A1116)})
    assert b.owner is None


def test_untrusted_robot_holds_not_patrols():
    b, _ = make()
    b.step(0, {'1091': view(area=A1091), '1116': view(avail=False, area=A1116)})
    assert b.modes == {'1091': 'patrol', '1116': 'hold'}
    # healthy again: must stay healthy hold_recover_s before patrolling
    b.step(1.0, {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.modes['1116'] == 'hold'
    b.step(2.0, {'1091': view(area=A1091), '1116': view(avail=False, area=A1116)})
    b.step(3.0, {'1091': view(area=A1091), '1116': view(area=A1116)})
    b.step(5.9, {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.modes['1116'] == 'hold'
    b.step(6.1, {'1091': view(area=A1091), '1116': view(area=A1116)})
    assert b.modes['1116'] == 'patrol'


def test_owner_keeps_tracking_while_locked_with_bad_localisation():
    b, ev = make()
    b.step(0, {'1091': view(area=A1091, locked=(2, 2)), '1116': view(area=A1116)})
    assert b.owner == '1091' and b.modes['1091'] == 'track'
    # AMCL goes bad but base_scanner is still locked -> keep tracking, no release, no flapping
    end = run(b, 0.2, 6.0, lambda t: {'1091': view(avail=False, area=A1091, locked_flag=True),
                                       '1116': view(area=A1116)})
    assert b.owner == '1091' and b.modes['1091'] == 'track'
    assert not any(k == 'release' for k, _ in ev)
    # lock lost too -> released to HOLD (not patrol)
    b.step(end, {'1091': view(avail=False, area=A1091, locked_flag=False), '1116': view(area=A1116)})
    assert b.owner is None and b.modes['1091'] == 'hold'


def test_no_flapping_when_owner_loses_localisation_unlocked():
    b, ev = make()
    b.step(0, {'1091': view(area=A1091), '1116': view(area=A1116, seen=[(7, 2)])})
    assert b.owner == '1116' and b.modes['1116'] == 'track'
    # 1116 not trusted and not locked; it still reports the person -> must not be re-assigned
    run(b, 0.2, 10.0, lambda t: {'1091': view(area=A1091),
                                  '1116': view(avail=False, area=A1116, locked_flag=False, seen=[(7, 2)])})
    modes = [d for k, d in ev if k == 'mode' and d.startswith('1116')]
    assert b.modes['1116'] == 'hold' and len(modes) == 3, modes      # idle->patrol, patrol->track, track->hold. No more.


def test_area_change_applies_immediately():
    b, _ = make()
    moved = [[0, 0], [3, 0], [3, 4], [0, 4]]       # 1091 area shrunk
    other = [[3, 0], [10, 0], [10, 4], [3, 4]]
    b.step(0, {'1091': view(area=A1091, seen=[(2, 2)]), '1116': view(area=A1116)})
    assert b.owner == '1091'
    run(b, 0.2, 2.0, lambda t: {'1091': view(area=moved, locked=(4, 2)), '1116': view(area=other)})
    assert b.owner == '1116'


def test_pick_area_prefix_and_switch():
    sq = [[0, 0], [1, 0], [1, 1]]
    zones = [{'name': 'S3 1091 영역 - 넓게', 'points': sq, 'enabled': False},
             {'name': 'S3 1091 영역 - 좁게', 'points': sq, 'enabled': True},
             {'name': 'S3 1116 영역', 'points': sq, 'enabled': True},
             {'name': '감속 구역 1', 'points': sq, 'enabled': True},
             {'name': 'S3 1091 영역 짧음', 'points': [[0, 0], [1, 1]], 'enabled': True}]   # < 3 points: ignored
    z, on, saved = C.pick_area(zones, 'S3 1091 영역')
    assert z['name'] == 'S3 1091 영역 - 좁게' and len(on) == 1 and len(saved) == 2
    zones[0]['enabled'] = True                          # two switched on -> first one, caller warns
    z, on, _ = C.pick_area(zones, 'S3 1091 영역')
    assert z['name'] == 'S3 1091 영역 - 넓게' and len(on) == 2
    for x in zones[:2]:
        x['enabled'] = False
    z, on, saved = C.pick_area(zones, 'S3 1091 영역')
    assert z is None and on == [] and len(saved) == 2
    z, _, _ = C.pick_area([{'name': '  S3 1116 영역  ', 'points': sq}], 'S3 1116 영역')   # exact name, spaces, no enabled key
    assert z is not None


# ----------------------------------------------------------------- 10-20 handover always acquires
def _handover_to_1116(b):
    """1091 tracks a person who walks into the 1116 area; returns the time after the handover."""
    b.step(0, {'1091': view(area=A1091, seen=[(4, 2)]), '1116': view(area=A1116)})
    t = run(b, 0.2, 1.6, lambda t: {'1091': view(area=A1091, locked=(6, 2)), '1116': view(area=A1116, pose=(9.5, 2, 0))})
    assert b.owner == '1116'
    return t


def test_handover_acquires_even_when_already_seen():
    b, ev = make()
    b.step(0, {'1091': view(area=A1091, seen=[(4, 2)]), '1116': view(area=A1116)})
    # person crosses and 1116 already sees it from where it patrols (3.5 m away)
    t = run(b, 0.2, 1.6, lambda t: {'1091': view(area=A1091, locked=(6, 2)),
                                    '1116': view(area=A1116, seen=[(6, 2)], pose=(9.5, 2, 0))})
    assert b.owner == '1116' and b.modes['1116'] == 'acquire' and b.modes['1091'] == 'patrol'
    # still far: keeps driving, no track even though it sees the person
    t = run(b, t, t + 3, lambda t: {'1091': view(area=A1091), '1116': view(area=A1116, seen=[(6, 2)], pose=(9.0, 2, 0))})
    assert b.modes['1116'] == 'acquire'
    assert 'moving' in b.acq_note['1116']
    # arrived -> track
    b.step(t, {'1091': view(area=A1091), '1116': view(area=A1116, seen=[(6, 2)], pose=(7.8, 2, 0))})
    assert b.modes['1116'] == 'track'
    assert any(k == 'handoff' for k, _ in ev)


def test_handover_arrived_but_unseen_waits_then_patrols_after_30s():
    b, _ = make()
    t = _handover_to_1116(b)
    assert b.modes['1116'] == 'acquire'
    t = run(b, t, t + 10, lambda t: {'1091': view(area=A1091), '1116': view(area=A1116, pose=(7.5, 2, 0))})
    assert b.modes['1116'] == 'acquire' and 'looking' in b.acq_note['1116']
    run(b, t, t + 25, lambda t: {'1091': view(area=A1091), '1116': view(area=A1116, pose=(7.5, 2, 0))})
    assert b.owner is None and b.modes['1116'] == 'patrol'


def test_handover_without_pose_never_tracks():
    b, _ = make()
    t = _handover_to_1116(b)
    run(b, t, t + 5, lambda t: {'1091': view(area=A1091), '1116': view(area=A1116, seen=[(6, 2)])})
    assert b.modes['1116'] == 'acquire' and b.acq_note['1116'] == 'no pose'


def test_handover_back_while_acquiring():
    b, ev = make()
    t = _handover_to_1116(b)
    assert b.modes['1116'] == 'acquire'
    # person walks slowly back into the 1091 area (seen by 1091 while it patrols) before 1116 arrives
    t0 = t
    run(b, t, t + 6, lambda t: {'1091': view(area=A1091, seen=[(max(3.5, 6 - 0.5 * (t - t0)), 2)], pose=(1, 2, 0)),
                                '1116': view(area=A1116, pose=(8.5, 2, 0))})
    assert b.owner == '1091' and b.modes['1091'] == 'acquire' and b.modes['1116'] == 'patrol'
    assert sum(1 for k, _ in ev if k == 'handoff') == 2


if __name__ == '__main__':
    n = 0
    for k, f in sorted(globals().items()):
        if k.startswith('test_') and callable(f):
            f()
            n += 1
            print('ok', k)
    print(f'{n} passed')


def test_handover_success_survives_short_release():
    """11-08: handoff #1 1091->1116, 1116 localisation dips (released), 1 s later 1116 re-assigned and tracks."""
    b, _ = make()
    b.running = True
    b.owner, b.est, b.est_t = '1116', (8.0, 2.0), 0.0
    b.handoffs, b.ho_pending = 1, ('1116', 1, 0.0)
    b.modes['1116'] = 'acquire'
    b._release(1.6, 'owner not usable (localisation 0.42 < 0.45)', to='hold')
    assert b.ho_pending is not None and b.handoffs_ok == 0
    b._assign('1116', (8.0, 2.0), True, 2.6, 'saw a person')            # not a handover: track directly
    assert b.modes['1116'] == 'track' and b.handoffs_ok == 1 and b.ho_pending is None
    assert b.tags['1116'] == ['S3-TRACK #1'], b.tags


def test_handover_fails_when_other_robot_takes_it():
    b, _ = make()
    b.running = True
    b.owner, b.est, b.est_t = '1116', (8.0, 2.0), 0.0
    b.handoffs, b.ho_pending = 1, ('1116', 1, 0.0)
    b._release(1.0, 'lost')
    b._assign('1091', (2.0, 2.0), True, 2.0, 'saw a person')
    assert b.handoffs_ok == 0 and b.ho_pending is None and b.tags['1116'] == ['S3-FAIL #1']
