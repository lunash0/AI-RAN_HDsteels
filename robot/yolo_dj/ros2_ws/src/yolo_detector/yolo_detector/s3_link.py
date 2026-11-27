"""Scenario 3 link: base_scanner <-> s3_coord on smc3 (2026-10-14).

The robot is the HTTP client (5G NAT). Every 1/S3_LINK_HZ s it POSTs its report
to {coord}/s3/report and gets back the command for this robot:
    {"mode": "track" | "passive" | "idle", "hint": [x, y] (base_link) | null, ...}
"track" = base_scanner may drive (follow / proximity stop / escape);
anything else = do not publish on /cmd_vel at all (Nav2 on smc3 may be driving).
If the coordinator has not answered for S3_LINK_TIMEOUT_SEC the command falls
back to "passive" -- losing the referee never leaves the wheels to us.
"""
import os
import subprocess
import threading
import time

# 11-08 '자세준비' wheel alignment: the coordinator puts "steer_home": <id> in the reply after the
# operator presses the button (scenario stopped). The robot runs this once per id, only while the
# scenario is not running and the wheels are not ours; the result goes back in every report.
STEER_SCRIPT = '/workspace/tools/s3_steer_home.sh'


class S3Link:
    def __init__(self, url, robot, report_fn, hz, timeout_sec, request_timeout, log):
        import requests                       # in the yolo image
        self._http = requests.Session()
        self.url = url.rstrip('/') + '/s3/report'
        self.robot = robot
        self._report_fn = report_fn
        self._period = 1.0 / float(hz)
        self._timeout = float(timeout_sec)
        self._req_timeout = float(request_timeout)
        self._log = log
        self._lock = threading.Lock()
        self._cmd = {'mode': 'passive', 'hint': None}
        self._ok_t = None
        self._err = ''
        self._was_ok = None
        self.sent = 0
        self.failed = 0
        self.steer = None                      # {'id', 'status': running|ok|already|error ...}
        self.seq = 0                           # DJ: number of coordinator replies (rail_face reference)
        threading.Thread(target=self._loop, name='s3-link', daemon=True).start()

    def command(self, now=None):
        """(mode, hint, link_ok). Stale link -> ('passive', None, False)."""
        now = time.monotonic() if now is None else now
        with self._lock:
            ok = self._ok_t is not None and now - self._ok_t <= self._timeout
            if not ok:
                return 'passive', None, False
            return self._cmd.get('mode') or 'passive', self._cmd.get('hint'), True

    def no_forward(self, now=None):
        """DJ 2026-11-27: the coordinator says the robot is at its door limit -> no forward motion
        (turning and backing away stay allowed). A stale link is already 'passive', so False here."""
        now = time.monotonic() if now is None else now
        with self._lock:
            ok = self._ok_t is not None and now - self._ok_t <= self._timeout
            return bool(ok and self._cmd.get('no_forward'))

    def rail_face(self, now=None):
        """DJ 2026-11-27 (3층 1116): while tracking on the recorded rail the coordinator says which way to face
        (rad, base_link, + = left) -> (face, seq) with seq = reply number (the robot corrects for its own turning
        since that reply). None = no rail rule (follow the person as before) or a stale link."""
        now = time.monotonic() if now is None else now
        with self._lock:
            ok = self._ok_t is not None and now - self._ok_t <= self._timeout
            f = self._cmd.get('rail_face') if ok else None
            return None if f is None else (float(f), self.seq)

    def _maybe_steer(self, cmd):
        sid = cmd.get('steer_home')
        if not sid or cmd.get('running') or cmd.get('mode') == 'track':
            return
        with self._lock:
            if self.steer is not None and self.steer.get('id') == sid:
                return
            self.steer = {'id': sid, 'status': 'running'}
        threading.Thread(target=self._steer_run, args=(sid,), name='s3-steer', daemon=True).start()

    def _steer_run(self, sid):
        self._log('warn', f'S3 STEER HOME #{sid}: aligning the swerve wheels to 0 ({STEER_SCRIPT})')
        status = 'error'
        try:
            p = subprocess.run(['bash', STEER_SCRIPT], stdin=subprocess.DEVNULL, capture_output=True,
                               text=True, timeout=120, env=dict(os.environ))
            last = [ln for ln in (p.stdout or '').splitlines() if ln.startswith('STEER_HOME')]
            res = last[-1][len('STEER_HOME '):] if last else f'error rc={p.returncode}'
            status = {'OK': 'ok', 'ALREADY_HOME': 'already'}.get(res, 'error ' + res if not res.startswith('error') else res)
        except Exception as exc:                       # noqa: BLE001
            status = f'error {exc!r}'[:120]
        with self._lock:
            if self.steer is not None and self.steer.get('id') == sid:
                self.steer = {'id': sid, 'status': status}
        self._log('warn' if status in ('ok', 'already') else 'error', f'S3 STEER HOME #{sid}: {status}')

    def _loop(self):
        while True:
            t0 = time.monotonic()
            try:
                body = self._report_fn()
                body['robot'] = self.robot
                with self._lock:
                    if self.steer is not None:
                        body['steer_home'] = dict(self.steer)
                r = self._http.post(self.url, json=body, timeout=self._req_timeout)
                r.raise_for_status()
                cmd = r.json()
                with self._lock:
                    self._cmd, self._ok_t, self._err = cmd, time.monotonic(), ''
                    self.seq += 1
                self._maybe_steer(cmd)
                self.sent += 1
                if self._was_ok is not True:
                    self._log('warn', f'S3 LINK UP -- coordinator {self.url} answers '
                                      f'(mode {cmd.get("mode")}, scenario running={cmd.get("running")})')
                self._was_ok = True
            except Exception as exc:                       # noqa: BLE001
                self.failed += 1
                with self._lock:
                    self._err = repr(exc)[:120]
                    stale = self._ok_t is None or time.monotonic() - self._ok_t > self._timeout
                # one failed request is not a lost link: report DOWN only once the command is stale
                if stale and self._was_ok is not False:
                    self._log('error', f'S3 LINK DOWN -- no answer for {self._timeout:.1f} s '
                                       f'({self._err}); base_scanner stays passive (no /cmd_vel) '
                                       f'until the coordinator answers')
                    self._was_ok = False
            dt = time.monotonic() - t0
            time.sleep(max(0.0, self._period - dt))
