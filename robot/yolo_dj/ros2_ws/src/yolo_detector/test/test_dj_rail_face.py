"""DJ 2026-11-27 당진 3층 1116: 판정 서버 답장의 rail_face(선로 위 추적 방향)를 로봇이 읽고 회전·전진을 정하는지."""
import math
import threading
import time

import pytest

requests = pytest.importorskip('requests')
from yolo_detector.s3_link import S3Link  # noqa: E402
from test_dj_no_forward import _Coord, _wait_ok  # noqa: E402


def test_rail_face_from_coordinator_with_reply_number():
    c = _Coord({'mode': 'track', 'running': True, 'no_forward': False, 'rail_face': 0.5})
    link = S3Link(c.url, '1116', lambda: {}, 20.0, 1.5, 0.5, lambda *a: None)
    _wait_ok(link)
    f, seq = link.rail_face()
    assert f == pytest.approx(0.5) and seq >= 1
    time.sleep(0.2)
    assert link.rail_face()[1] > seq                  # every reply is a new reference
    c.reply = {'mode': 'track', 'running': True, 'rail_face': None}
    time.sleep(0.3)
    assert link.rail_face() is None                   # no rail rule -> follow the person as before
    c.srv.shutdown()


def test_rail_face_absent_like_pangyo_and_1124():
    c = _Coord({'mode': 'track', 'running': True})
    link = S3Link(c.url, '1124', lambda: {}, 20.0, 1.5, 0.5, lambda *a: None)
    _wait_ok(link)
    assert link.rail_face() is None
    c.srv.shutdown()


def test_rail_face_none_when_link_stale():
    link = S3Link('http://127.0.0.1:9', '1116', lambda: {}, 20.0, 0.3, 0.2, lambda *a: None)
    time.sleep(0.5)
    assert link.rail_face() is None


class _FakeLink:
    def __init__(self, face, seq=1):
        self.v = (face, seq)

    def rail_face(self):
        return self.v


class _Scanner:
    """Just the attributes BaseScanner._dj_rail_w uses."""

    def __init__(self, face, odom=0.0):
        self._s3 = _FakeLink(face)
        self._lock = threading.Lock()
        self._odom_accum, self._odom_seen, self._openloop_accum = odom, True, 0.0
        self._track_w = 0.0


def _rail_w():
    pytest.importorskip('rclpy')
    from yolo_detector.base_scanner import BaseScanner
    for k in ('DJ_RAIL_KP', 'DJ_RAIL_DEADBAND', 'DJ_RAIL_FACE_DEG'):
        setattr(_Scanner, k, getattr(BaseScanner, k))
    return BaseScanner


def test_turns_toward_face_and_no_forward_until_aligned():
    B = _rail_w()
    s = _Scanner(math.radians(90))
    w, aligned = B._dj_rail_w(s)
    assert w > 0 and not aligned                       # turn left, do not drive
    for _ in range(20):                                # slew-limited ramp up to the tracking ceiling
        w, aligned = B._dj_rail_w(s)
    from yolo_detector import base_safety as S
    assert w == pytest.approx(S.TRACK_MAX_ANGULAR_SPEED)


def test_own_turning_since_the_reply_is_taken_off():
    B = _rail_w()
    s = _Scanner(math.radians(90), odom=0.0)
    B._dj_rail_w(s)                                    # reference: face 90 deg at odom 0
    s._odom_accum = math.radians(80)                   # robot has turned 80 deg left since that reply
    s._track_w = 0.0
    w, aligned = B._dj_rail_w(s)
    assert aligned                                     # 10 deg left -> within 15 deg: forward allowed
    s._odom_accum = math.radians(90)
    s._track_w = 0.0
    w, aligned = B._dj_rail_w(s)
    assert w == 0.0 and aligned                        # inside the 3 deg deadband: stop turning


def test_no_rail_rule_returns_none():
    B = _rail_w()
    s = _Scanner(0.0)
    s._s3.v = None
    s._s3.rail_face = lambda: None
    assert B._dj_rail_w(s) is None
