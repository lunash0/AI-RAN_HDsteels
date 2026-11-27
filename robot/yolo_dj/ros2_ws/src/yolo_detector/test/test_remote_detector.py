"""Pure-logic tests for the robot-side remote (server) detector and its failover."""
import pytest

from yolo_detector import remote_detector as RD


def test_parse_detections_to_persons_tuple_format():
    resp = {"width": 672, "height": 376, "detections": [
        {"xyxy": [100.0, 50.0, 200.0, 300.0], "conf": 0.91, "id": 3},
        {"xyxy": [400.0, 60.0, 500.0, 310.0], "conf": 0.77, "id": None}],
        "infer_ms": 6.1, "server_time": 1.0, "client_stamp": 0.9, "seq": 1, "model": "yolo11m"}
    persons, (w, h) = RD.parse_detections(resp)
    assert (w, h) == (672, 376)
    assert persons == [(0.91, [100.0, 50.0, 200.0, 300.0], 3), (0.77, [400.0, 60.0, 500.0, 310.0], None)]


def test_parse_detections_rejects_missing_fields():
    with pytest.raises(RD.BadResponse):
        RD.parse_detections({"detections": "nope"})


def test_failover_starts_remote_and_switches_to_local_after_outage():
    f = RD.Failover(outage_sec=1.0, recover_after_ok=3, min_local_sec=5.0)
    assert f.mode(now=0.0) == "remote"
    f.remote_failed(now=0.2); f.remote_failed(now=0.6)
    assert f.mode(now=0.9) == "remote"          # outage < 1.0 s
    f.remote_failed(now=1.3)
    assert f.mode(now=1.3) == "local"           # 1.1 s since first failure -> local


def test_failover_returns_to_remote_after_consecutive_ok_probes_and_min_local_time():
    f = RD.Failover(outage_sec=1.0, recover_after_ok=3, min_local_sec=5.0)
    f.remote_failed(now=0.0); f.remote_failed(now=1.5)
    assert f.mode(now=1.5) == "local"
    f.remote_ok(now=2.0); f.remote_ok(now=2.5); f.remote_ok(now=3.0)
    assert f.mode(now=3.0) == "local"           # 3 ok but only 1.5 s in local (< 5 s)
    f.remote_ok(now=7.0)
    assert f.mode(now=7.0) == "remote"
    assert f.switch_count == 2


def test_failover_single_ok_resets_outage_window():
    f = RD.Failover(outage_sec=1.0, recover_after_ok=3, min_local_sec=5.0)
    f.remote_failed(now=0.0)
    f.remote_ok(now=0.5)
    f.remote_failed(now=1.2)                    # new window starts here
    assert f.mode(now=1.2) == "remote"


# ------------------------------------------------------------ pipelining
# With several requests in flight, responses can come back out of order.
# Only a result newer than the last applied one may update the tracker state.
def test_result_order_accepts_increasing_seq_and_drops_stale():
    o = RD.ResultOrder()
    assert o.accept(1) is True
    assert o.accept(3) is True
    assert o.accept(2) is False          # older than 3 -> dropped
    assert o.accept(3) is False          # duplicate
    assert o.accept(4) is True
    assert o.dropped == 2


def test_inflight_budget_limits_concurrent_requests():
    b = RD.InflightBudget(max_inflight=3)
    assert b.try_acquire() and b.try_acquire() and b.try_acquire()
    assert b.try_acquire() is False
    b.release()
    assert b.try_acquire() is True
    assert b.inflight == 3


def test_new_session_id_is_random_hex_per_call():
    a, b = RD.new_session_id(), RD.new_session_id()
    assert a != b and len(a) >= 8 and all(c in "0123456789abcdef" for c in a)
