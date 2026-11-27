"""DJ 2026-11-27 당진: 로봇 폴더 ~/yolo_dj, 컨테이너 yolo_dj_detector (1116 의 판교 ~/yolo 는 건드리지 않음).

시나리오 3 판정 화면 '준비 버튼' -- smc3 에서 로봇 역터널 ssh 로 추적 프로그램을 켜고 끈다 (2026-11-09).

  ⓪ 점검     : ssh 접속·호스트 이름 확인(1091 포트에 정말 1091 이 붙었는지), 추적 프로그램 상태(읽기만)
  ① 추적 켜기 : 로봇 ~/yolo_dj/run_scan.sh --s3 --execute --no-gui 를 백그라운드로 (판정 서버가 track 을 줄 때만 바퀴 사용)
                로그 ~/yolo_dj/logs/s3_button_<시각>.log (+ s3_button_latest.log 링크)
     끄기     : ~/yolo_dj/run_scan.sh --stop
  ssh: 로봇이 smc3 로 열어둔 역터널 localhost:<ssh_port> (1091 = 22091, 1116 = 22116), 키 /keys/id_s3 (컨테이너 읽기 전용).
표준 라이브러리만 쓴다.
"""
import os
import subprocess
import threading
import time

KEY = os.environ.get('S3_SSH_KEY', '/keys/id_s3')
KNOWN = os.environ.get('S3_SSH_KNOWN', '/coord/ssh_known_hosts')
USER = 'robotis'

START_CMD = (
    'cd ~/yolo_dj && mkdir -p logs && L=logs/s3_button_$(date +%Y%m%d_%H%M%S).log && '
    'ln -sfn "$(basename "$L")" logs/s3_button_latest.log && '
    '(nohup setsid ./run_scan.sh --s3 --execute --no-gui > "$L" 2>&1 < /dev/null &) && echo "$L"')
STOP_CMD = 'cd ~/yolo_dj && ./run_scan.sh --stop'
STATUS_CMD = (
    'echo "HOST=$(hostname)"; '
    'P=$(cat ~/yolo_dj/.s3_supervisor.pid 2>/dev/null); '
    'if [ -n "$P" ] && kill -0 "$P" 2>/dev/null; then echo SUP=1; else echo SUP=0; fi; '
    'echo "CT=$(docker ps --filter name=^yolo_dj_detector$ --format "{{.Status}}" 2>/dev/null)"')
TAIL_CMD = 'tail -n 6 ~/yolo_dj/logs/s3_button_latest.log 2>/dev/null'

# run_scan.sh 가 바로 끝나는 경우 (점검 실패 등) 로그에 남는 문구
FAIL_MARKS = ('ROBOT NOT READY', '[FAIL]', 'unknown option', 'scenario-3 supervisor stopped')


def ssh_argv(port, cmd, connect_s=5):
    return ['ssh', '-i', KEY, '-p', str(port), '-o', 'BatchMode=yes', '-o', f'ConnectTimeout={connect_s}',
            '-o', 'StrictHostKeyChecking=accept-new', '-o', f'UserKnownHostsFile={KNOWN}',
            '-o', 'ServerAliveInterval=5', '-o', 'LogLevel=ERROR', f'{USER}@localhost', cmd]


def parse_status(text):
    out = {'host': None, 'supervisor': False, 'container': ''}
    for line in (text or '').splitlines():
        k, _, v = line.partition('=')
        if k == 'HOST':
            out['host'] = v.strip()
        elif k == 'SUP':
            out['supervisor'] = v.strip() == '1'
        elif k == 'CT':
            out['container'] = v.strip()
    return out


def host_matches(name, host):
    """1091 포트에 1091 이 붙었는지: 호스트 이름이 로봇 번호로 끝나야 함 (예 'ffw-sg2-1091')."""
    return bool(host) and host.strip().endswith(str(name))


class RobotRemote:
    """한 로봇의 ssh 원격 실행. 모든 동작은 별도 스레드 -- 판정 루프·HTTP 응답을 막지 않는다."""

    def __init__(self, name, port, runner=None, event=None):
        self.name = name
        self.port = port
        self.run_cmd = runner or self._run
        self.event = event or (lambda kind, detail: None)
        self.lock = threading.Lock()
        self.busy = False
        self.op = None            # 'check' | 'start' | 'stop'
        self.status = 'idle'      # idle | running | ok | fail
        self.msg = ''
        self.t = 0.0
        self.log_tail = ''
        self.remote = None        # parse_status() 결과 (마지막 점검)

    def _run(self, cmd, timeout):
        try:
            p = subprocess.run(ssh_argv(self.port, cmd), capture_output=True, text=True, timeout=timeout)
            return p.returncode, (p.stdout or '') + (p.stderr or '')
        except subprocess.TimeoutExpired:
            return 124, f'ssh timeout ({timeout} s)'
        except OSError as e:
            return 127, str(e)

    def snapshot(self):
        with self.lock:
            return {'op': self.op, 'status': self.status, 'msg': self.msg, 'busy': self.busy,
                    'age_s': round(time.time() - self.t, 1) if self.t else None,
                    'log_tail': self.log_tail, 'remote': self.remote, 'port': self.port}

    def _set(self, status, msg, **kw):
        with self.lock:
            self.status, self.msg, self.t = status, msg, time.time()
            for k, v in kw.items():
                setattr(self, k, v)

    def _begin(self, op):
        with self.lock:
            if self.busy:
                return False
            self.busy, self.op, self.status, self.msg, self.t = True, op, 'running', '', time.time()
            return True

    def _end(self):
        with self.lock:
            self.busy = False

    # ---------------------------------------------------------------- 점검 (읽기만)
    def check_sync(self):
        rc, out = self.run_cmd(STATUS_CMD, 12)
        if rc != 0:
            self._set('fail', f'ssh 접속 실패 (역터널 :{self.port}) — {out.strip()[-160:]}', remote=None)
            return False
        st = parse_status(out)
        if not host_matches(self.name, st['host']):
            self._set('fail', f"포트 {self.port} 에 다른 로봇이 붙어 있음 (hostname {st['host']})", remote=st)
            return False
        run = '추적 프로그램 켜져 있음' if st['supervisor'] or st['container'] else '추적 프로그램 꺼져 있음'
        self._set('ok', f"ssh OK ({st['host']}) · {run}", remote=st)
        return True

    def check(self):
        if not self._begin('check'):
            return False
        def job():
            try:
                self.check_sync()
            finally:
                self._end()
        threading.Thread(target=job, daemon=True).start()
        return True

    # ---------------------------------------------------------------- 켜기 / 끄기
    def start(self, connected, timeout_s=150):
        """connected(): 이 로봇 base_scanner 보고가 판정 서버에 들어오는지 (= 켜짐 확인)."""
        if not self._begin('start'):
            return False
        def job():
            try:
                if not self.check_sync():                  # 호스트 확인 없이 켜지 않는다
                    return
                if self.remote and (self.remote['supervisor'] or self.remote['container']) and connected():
                    self._set('ok', '이미 켜져 있고 보고 중')
                    return
                rc, out = self.run_cmd(START_CMD, 20)
                if rc != 0:
                    self._set('fail', f'시작 명령 실패 — {out.strip()[-160:]}')
                    return
                log = out.strip().splitlines()[-1] if out.strip() else ''
                self.event('scanner', f'{self.name}: run_scan.sh --s3 --execute started ({log})')
                self._set('running', f'로봇 점검·시작 중 (약 30~60 s) — {log}')
                t0 = time.time()
                while time.time() - t0 < timeout_s:
                    time.sleep(3)
                    _, tail = self.run_cmd(TAIL_CMD, 8)
                    with self.lock:
                        self.log_tail = tail.strip()[-600:]
                    if connected():
                        self._set('ok', '켜짐 — 판정 서버에 보고 들어옴')
                        return
                    if any(m in tail for m in FAIL_MARKS) and 'S3 SUPERVISOR' not in tail:
                        self._set('fail', '로봇 점검 실패 — 아래 로그 확인 (모터/카메라/라이다)')
                        return
                self._set('fail', f'{timeout_s} s 안에 보고가 안 들어옴 — 아래 로그 확인')
            finally:
                self._end()
        threading.Thread(target=job, daemon=True).start()
        return True

    def stop(self):
        if not self._begin('stop'):
            return False
        def job():
            try:
                rc, out = self.run_cmd(STOP_CMD, 30)
                if rc == 0:
                    self._set('ok', '꺼짐 (자동 재시작 끔)')
                    self.event('scanner', f'{self.name}: run_scan.sh --stop')
                else:
                    self._set('fail', f'끄기 실패 — {out.strip()[-160:]}')
            finally:
                self._end()
        threading.Thread(target=job, daemon=True).start()
        return True
