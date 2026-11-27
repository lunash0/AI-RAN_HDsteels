"""remote_detector -- robot-side pieces for running YOLO on the smc3 server.

Pure logic only (unit-tested in test/test_remote_detector.py):
  * parse_detections(): server JSON -> the (conf, [x1,y1,x2,y2], track_id) tuples
    that base_scanner already consumes, so everything after detection
    (leftmost selection, id lock, lidar distance, proximity stop) is untouched.
  * Failover: remote <-> local switching policy. Remote is preferred; after
    `outage_sec` of continuous failures we run YOLO on the robot; we only go
    back once the server answered `recover_after_ok` consecutive probes AND we
    have been local for at least `min_local_sec` (no flapping).
The HTTP client itself lives in base_scanner (needs requests + ROS types).
"""


class BadResponse(ValueError):
    """Server JSON does not match the /detect contract."""


def parse_detections(resp: dict):
    try:
        w, h = int(resp["width"]), int(resp["height"])
        dets = resp["detections"]
        if not isinstance(dets, list):
            raise TypeError("detections not a list")
        persons = []
        for d in dets:
            x1, y1, x2, y2 = (float(v) for v in d["xyxy"])
            tid = d.get("id")
            persons.append((float(d["conf"]), [x1, y1, x2, y2],
                            None if tid is None else int(tid)))
        return persons, (w, h)
    except (KeyError, TypeError, ValueError) as exc:
        raise BadResponse(str(exc)) from exc


class Failover:
    def __init__(self, outage_sec=1.0, recover_after_ok=3, min_local_sec=5.0):
        self.outage_sec = float(outage_sec)
        self.recover_after_ok = int(recover_after_ok)
        self.min_local_sec = float(min_local_sec)
        self._mode = "remote"
        self._first_fail = None
        self._ok_streak = 0
        self._local_since = None
        self.switch_count = 0

    def remote_failed(self, now):
        self._ok_streak = 0
        if self._first_fail is None:
            self._first_fail = now
        if self._mode == "remote" and now - self._first_fail >= self.outage_sec:
            self._mode = "local"
            self._local_since = now
            self.switch_count += 1

    def remote_ok(self, now):
        self._first_fail = None
        self._ok_streak += 1
        if (self._mode == "local" and self._ok_streak >= self.recover_after_ok
                and now - self._local_since >= self.min_local_sec):
            self._mode = "remote"
            self._local_since = None
            self._ok_streak = 0
            self.switch_count += 1

    def mode(self, now):
        return self._mode


# ---------------------------------------------------------------- pipelining
class ResultOrder:
    """Accept only results newer than the last applied one.

    With several requests in flight (see InflightBudget) responses may return
    out of order; feeding an older frame's boxes after a newer one would make
    the tracker jump backwards, so older/duplicate seq numbers are dropped.
    """

    def __init__(self):
        self.last_seq = 0
        self.dropped = 0

    def accept(self, seq):
        if seq is None:
            return True
        if seq <= self.last_seq:
            self.dropped += 1
            return False
        self.last_seq = seq
        return True


class InflightBudget:
    """Counts requests currently in flight; try_acquire() refuses beyond max."""

    def __init__(self, max_inflight=3):
        self.max_inflight = int(max_inflight)
        self.inflight = 0

    def try_acquire(self):
        if self.inflight >= self.max_inflight:
            return False
        self.inflight += 1
        return True

    def release(self):
        self.inflight = max(0, self.inflight - 1)


def new_session_id():
    """Random per-process id sent as X-Session (see server client_key)."""
    import uuid
    return uuid.uuid4().hex[:12]
