"""11-09 판정 화면 카메라 패널: 침입자 ByteTrack id (빨간 박스) 고르기. 판정 로직과 무관 (표시 전용)."""
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s3_coord as C  # noqa: E402


def make():
    cfg = {'robots': {'1091': {'wmc': 'http://127.0.0.1:1', 'zone': 'S3 1091 영역'},
                      '1116': {'wmc': 'http://127.0.0.1:2', 'zone': 'S3 1116 영역'}}, 'params': {}}
    c = C.Coordinator(cfg, tempfile.mkdtemp())
    now = time.time()
    for r in c.robots.values():
        r.state = {'pose': [0.0, 0.0, 0.0], 'loc': 0.9}
        r.report_t = now
    return c, now


def test_locked_robot_uses_its_lock_id():
    c, now = make()
    c.robots['1091'].report = {'locked': True, 'lock_id': 7, 'persons': [[2.0, 0.0, 0.9, 7], [3.0, 1.0, 0.8, 9]]}
    assert c.intruder_id('1091', now) == 7


def test_other_robot_picks_person_nearest_to_estimate():
    c, now = make()
    c.brain.est, c.brain.est_t = (2.0, 0.1), now
    c.robots['1116'].report = {'locked': False, 'persons': [[2.1, 0.0, 0.9, 4], [5.0, 0.0, 0.9, 5]]}
    assert c.intruder_id('1116', now) == 4


def test_nobody_within_gate_or_stale_or_old_robot_format():
    c, now = make()
    c.brain.est, c.brain.est_t = (2.0, 0.0), now
    c.robots['1116'].report = {'persons': [[3.5, 0.0, 0.9, 4]]}          # 1.5 m away
    assert c.intruder_id('1116', now) is None
    c.robots['1116'].report = {'persons': [[2.0, 0.0, 0.9]]}             # robot without the 11-09 id field
    assert c.intruder_id('1116', now) is None
    c.robots['1116'].report = {'persons': [[2.0, 0.0, 0.9, 4]]}
    c.brain.est_t = now - 5                                               # estimate too old
    assert c.intruder_id('1116', now) is None
    c.brain.est_t = now
    c.robots['1116'].report_t = now - 3                                  # report too old
    assert c.intruder_id('1116', now) is None
