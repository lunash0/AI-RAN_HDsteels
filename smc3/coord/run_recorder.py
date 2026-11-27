"""시나리오 3 회차 기록 (2026-11-10) -- 시험 1회(④ 시작 ~ 정지)마다 로그를 한 폴더에 모은다.

  저장 위치 (smc3)  /home/s3dj/runs/YYYYMMDD/run_NN_HHMMSS/   (컨테이너 안 /runs, KST 날짜·시각, NN = 그날 몇 번째)
    run.json               요약: 시작·끝(KST + 유닉스 초), 인계 시도·성공, 파일별 줄 수·수집 결과
    2-1_robot_<n>.log      로봇 추적 프로그램 로그(그 구간, 원본 줄)        <- 정지 때 ssh 로 로봇에서 잘라 받음
    2-2_ros_<n>.jsonl      /amcl_pose, /odom(10 Hz), /cmd_vel, /cmd_vel_nav  <- 회차 동안 ROS 도메인 31/32 구독
    3-1_remote_<n>.log     REMOTE 성능 줄·서버/로컬 전환 줄 (2-1 에서 골라냄)
    3-2_visionai_access.jsonl  사람 인식(VisionAI) 서버 요청 기록 중 로봇 /detect 만 (원본 줄)  <- 시작 때 파일 위치 기억
    judge_events.jsonl     그 회차 판정 서버 이벤트 (원본 줄)                  <- 회차 동안 실시간 기록
    handoff_report.txt     인계 집계표 (s3_handoff_report.py 결과)
    timeline.log           전부를 KST 시각 순으로 합침. VisionAI 요청·/odom 은 1초에 1줄로 요약

판정 로직과 무관하다: 여기서 나는 오류는 기록(run.json, 이벤트)만 하고 판정 서버를 멈추지 않는다.
로봇에는 로그 읽기만 한다 (명령 없음). 표준 라이브러리 + (있으면) rclpy.
snapshot()['live'] = 판정 화면 아래 로봇 실시간 표 (위치/속도·VisionAI 요청), log_since() = 실시간 로그 창 (judge_events).
"""
import datetime
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

KST = datetime.timezone(datetime.timedelta(hours=9))
RUN_ID_RE = re.compile(r'^\d{8}/run_\d{2,}_\d{6}$')
ROBOT_LINE_RE = re.compile(r'^\[[^\]]*\] \[(?:DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\] \[(\d+(?:\.\d+)?)\] \[[^\]]*\]: ?(.*)$')
REMOTE_RE = re.compile(r'^\s*(REMOTE \d|REMOTE DETECTOR|YOLO \d|VisionAI \d)|FALLING BACK TO LOCAL')   # 11-10 로봇 문구 YOLO -> VisionAI (옛 로그도 인식)
ROBOT_MARGIN_S = 1.0          # 로봇 시계가 smc3 보다 약 0.75 s 빠름 -> 구간 앞뒤 1 s 여유
TIMELINE_TAG_W = 13          # 'VisionAI 1091'

# 로봇에서 실행 (DJ: ~/yolo_dj/logs): ~/yolo_dj/logs/s3_*.log 중 구간 [t0, t1] 의 줄만 출력 (읽기만). argv: t0 t1 [logdir]
ROBOT_SLICE_SCRIPT = r'''
import glob, os, re, sys
t0, t1 = float(sys.argv[1]), float(sys.argv[2])
d = sys.argv[3] if len(sys.argv) > 3 else os.path.expanduser('~/yolo_dj/logs')
pat = re.compile(r'\] \[(?:DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\] \[(\d+(?:\.\d+)?)\]')
files = [f for f in glob.glob(os.path.join(d, 's3_*.log')) if not os.path.islink(f) and os.path.getmtime(f) >= t0]
files.sort(key=os.path.getmtime)
out = sys.stdout
for f in files:
    keep = False
    with open(f, 'rb') as fh:
        for raw in fh:
            line = raw.decode('utf-8', 'replace').rstrip('\r\n')
            m = pat.search(line)
            if m:
                t = float(m.group(1))
                keep = t0 <= t <= t1
            if keep:
                out.write(line + '\n')
'''


def kst_str(t, fmt='%Y-%m-%d %H:%M:%S'):
    return datetime.datetime.fromtimestamp(t, KST).strftime(fmt)


def kst_ms(t):
    d = datetime.datetime.fromtimestamp(t, KST)
    return d.strftime('%H:%M:%S.') + f'{d.microsecond // 1000:03d}'


def iso_to_unix(s):
    return datetime.datetime.fromisoformat(s).timestamp()


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ------------------------------------------------------------------ 파싱 (테스트 대상)
def split_robot_lines(lines):
    """로봇 로그 줄 -> (2-1 전부, 3-1 성능 줄). 원본 줄 그대로."""
    remote = []
    for ln in lines:
        m = ROBOT_LINE_RE.match(ln)
        if m and REMOTE_RE.search(m.group(2)):
            remote.append(ln)
    return list(lines), remote


def robot_timeline(name, lines):
    """시각이 없는 줄(run_scan.sh 출력)은 바로 앞 줄의 시각을 쓴다."""
    out, last = [], None
    for ln in lines:
        m = ROBOT_LINE_RE.match(ln)
        if m:
            last = float(m.group(1))
            text = m.group(2)
        else:
            text = ln.strip()
            if not text or last is None:
                continue
        tag = f'REMOTE {name}' if (m and REMOTE_RE.search(text)) else f'ROBOT {name}'
        out.append((last, tag, text))
    return out


def slice_yolo(path, offset, t0, t1, ips):
    """yolo_access.jsonl 의 offset(시작 때 파일 크기)부터 읽어 구간 안 로봇 /detect 줄만 (원본 줄, 파싱한 dict)."""
    out = []
    try:
        size = os.path.getsize(path)
    except OSError:
        return None
    start = offset if (offset is not None and 0 <= offset <= size) else 0     # 파일이 바뀌었으면 처음부터
    with open(path, 'rb') as f:
        f.seek(start)
        for raw in f:
            line = raw.decode('utf-8', 'replace').rstrip('\r\n')
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if d.get('path') != '/detect' or d.get('client') not in ips:
                continue
            try:
                ts = iso_to_unix(d['ts'])
            except (KeyError, ValueError, TypeError):
                continue
            if t0 <= ts <= t1:
                out.append((line, d, ts))
    return out


def yolo_timeline(recs, ip_names):
    """로봇별 1초에 1줄: 요청 수, 평균 처리 ms, 오류 수."""
    buckets = {}
    for _, d, ts in recs:
        k = (int(ts), ip_names.get(d.get('client'), d.get('client')))
        b = buckets.setdefault(k, [0, 0.0, 0])
        b[0] += 1
        b[1] += float(d.get('ms') or 0)
        if d.get('status') != 200:
            b[2] += 1
    out = []
    for (sec, name), (n, ms, err) in sorted(buckets.items()):
        out.append((float(sec), f'VisionAI {name}', f'{n} req/s avg {ms / n:.0f}ms' + (f' err {err}' if err else '')))
    return out


def ros_timeline(name, recs):
    """/amcl_pose·/cmd_vel·/cmd_vel_nav 는 그대로, /odom 은 1초에 1줄(그 초의 마지막 값)."""
    out, odom_last = [], {}
    for r in recs:
        tp, t = r.get('topic'), r.get('t', 0.0)
        if tp == '/odom':
            odom_last[int(t)] = r
        elif tp == '/amcl_pose':
            out.append((t, f'ROS {name}', f"/amcl_pose x={r['x']:.2f} y={r['y']:.2f} yaw={r['yaw']:.2f}"))
        elif tp in ('/cmd_vel', '/cmd_vel_nav'):
            out.append((t, f'ROS {name}', f"{tp} vx={r['vx']:+.3f} wz={r['wz']:+.3f}"))
    for sec, r in odom_last.items():
        out.append((float(sec), f'ROS {name}', f"/odom vx={r['vx']:+.3f} wz={r['wz']:+.3f} x={r['x']:.2f} y={r['y']:.2f}"))
    return out


def judge_timeline(events):
    return [(e.get('t', 0.0), 'JUDGE', f"{e.get('event')} {e.get('detail')}") for e in events]


def format_timeline(entries):
    order = {'JUDGE': 0}
    entries = sorted(entries, key=lambda e: (e[0], order.get(e[1], 1)))
    return ''.join(f'{kst_ms(t)}  [{tag:<{TIMELINE_TAG_W}}]  {text}\n' for t, tag, text in entries)


# ------------------------------------------------------------------ ROS 토픽 기록 (회차 동안)
class TopicRecorder:
    """한 로봇 ROS 도메인(31/32)의 위치·속도 토픽을 jsonl 로. nav_direct.DirectNav 와 같은 방식(도메인별 Context)."""

    TOPICS = ('/amcl_pose', '/odom', '/cmd_vel', '/cmd_vel_nav')

    def __init__(self, domain, path, odom_hz=10.0):
        self.domain, self.path, self.odom_period = int(domain), path, 1.0 / odom_hz
        self.lock = threading.Lock()
        self.count, self.error = 0, ''
        self.latest = {}               # 11-10 판정 화면 실시간 칸: 토픽별 마지막 값
        self._f = self._ctx = self._node = self._ex = None
        self._odom_t = 0.0

    def start(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import Odometry
        self._f = open(self.path, 'a', encoding='utf-8')
        self._ctx = Context()
        rclpy.init(context=self._ctx, domain_id=self.domain)
        self._node = Node(f's3dj_rec_{self.domain}', context=self._ctx)
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)   # 신뢰/비신뢰 발행자 모두와 연결됨
        self._node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, qos)
        self._node.create_subscription(Odometry, '/odom', self._on_odom, qos)
        self._node.create_subscription(Twist, '/cmd_vel', lambda m: self._on_twist('/cmd_vel', m), qos)
        self._node.create_subscription(Twist, '/cmd_vel_nav', lambda m: self._on_twist('/cmd_vel_nav', m), qos)
        self._ex = SingleThreadedExecutor(context=self._ctx)
        self._ex.add_node(self._node)
        threading.Thread(target=self._ex.spin, name=f'rec{self.domain}', daemon=True).start()

    def _write(self, rec):
        with self.lock:
            if self._f is None:
                return
            self._f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            self.count += 1
            self.latest[rec['topic']] = rec

    @staticmethod
    def _stamp(h):
        return round(h.stamp.sec + h.stamp.nanosec * 1e-9, 3)

    def _on_amcl(self, m):
        p, c = m.pose.pose, m.pose.covariance
        self._write({'t': round(time.time(), 3), 'topic': '/amcl_pose', 'stamp': self._stamp(m.header),
                     'x': round(p.position.x, 3), 'y': round(p.position.y, 3), 'yaw': round(quat_yaw(p.orientation), 3),
                     'cov_xx': round(c[0], 4), 'cov_yy': round(c[7], 4), 'cov_yaw': round(c[35], 4)})

    def _on_odom(self, m):
        now = time.time()
        if now - self._odom_t < self.odom_period:          # 10 Hz 로 줄임
            return
        self._odom_t = now
        p, v = m.pose.pose, m.twist.twist
        self._write({'t': round(now, 3), 'topic': '/odom', 'stamp': self._stamp(m.header),
                     'x': round(p.position.x, 3), 'y': round(p.position.y, 3), 'yaw': round(quat_yaw(p.orientation), 3),
                     'vx': round(v.linear.x, 3), 'vy': round(v.linear.y, 3), 'wz': round(v.angular.z, 3)})

    def _on_twist(self, topic, m):
        self._write({'t': round(time.time(), 3), 'topic': topic,
                     'vx': round(m.linear.x, 3), 'vy': round(m.linear.y, 3), 'wz': round(m.angular.z, 3)})

    def stop(self):
        try:
            if self._ex is not None:
                self._ex.shutdown(timeout_sec=2.0)
            if self._node is not None:
                self._node.destroy_node()
            if self._ctx is not None:
                import rclpy
                rclpy.shutdown(context=self._ctx)
        except Exception as e:                       # noqa: BLE001
            self.error = f'stop: {e}'[:160]
        with self.lock:
            if self._f is not None:
                self._f.close()
                self._f = None
        return self.count


# ------------------------------------------------------------------ 회차 관리
class RunRecorder:
    """robots: [{'name': '1091', 'ssh_port': 22091, 'domain': 31, 'ue_ip': '172.16.1.193'}, ...]
    runner(port, cmd, stdin, timeout) -> (rc, stdout)  (테스트에서 바꿔 끼움)
    log(kind, detail) : 판정 서버 이벤트 (판정 서버 _event)."""

    FILES_ROBOT = ('2-1_robot_{n}.log', '3-1_remote_{n}.log', '2-2_ros_{n}.jsonl')

    def __init__(self, robots, runs_dir='/runs', yolo_log='/groot_logs/visionai_person_access.jsonl',
                 report_tool=None, record_topics=True, runner=None, log=None):
        self.robots = list(robots)
        self.runs_dir, self.yolo_log = runs_dir, yolo_log
        self.report_tool = report_tool or os.path.join(os.path.dirname(os.path.abspath(__file__)), 's3_handoff_report.py')
        self.record_topics = record_topics
        self.runner = runner or self._ssh_run
        self.log = log or (lambda kind, detail: None)
        self.lock = threading.Lock()
        self.cur = None            # 기록 중인 회차 dict
        self.last = None           # 마지막으로 끝난(또는 수집 중인) 회차 요약
        self._topics = {}
        self._judge_f = None
        # 11-10 판정 화면 아래 실시간 칸 -- 직전 회차 내용은 다음 시작 전까지 그대로
        from live_board import YoloStats
        self.yolo = YoloStats(yolo_log, {r['ue_ip']: r['name'] for r in self.robots if r.get('ue_ip')})
        self._ros_frozen = {}
        self._log_run = None       # 실시간 로그 창: 그 회차 id 와 judge_events 줄 (event dict)
        self._log = []
        self._log_base = 0         # 앞에서 잘라 낸 줄 수 (줄 번호는 회차 처음부터 셈)

    # --------------------------------------------------------- 내부 도구
    @staticmethod
    def _ssh_run(port, cmd, stdin, timeout):
        from robot_remote import ssh_argv
        try:
            p = subprocess.run(ssh_argv(port, cmd), input=stdin, capture_output=True, text=True,
                               encoding='utf-8', errors='replace', timeout=timeout)
            return p.returncode, (p.stdout or '') if p.returncode == 0 else (p.stderr or p.stdout or '')
        except subprocess.TimeoutExpired:
            return 124, f'ssh timeout ({timeout} s)'
        except OSError as e:
            return 127, str(e)

    def _dir(self, run_id):
        return os.path.join(self.runs_dir, run_id)

    def _write_json(self, run):
        path = os.path.join(self._dir(run['id']), 'run.json')
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            json.dump(run, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    def _summary(self, run):
        return {'id': run['id'], 'number': run['number'], 'status': run['status'],
                'start_kst': run['start']['kst'], 'end_kst': (run.get('end') or {}).get('kst'),
                'duration_s': run.get('duration_s'),
                'handoffs': run.get('handoffs'), 'failed': [k for k, v in (run.get('files') or {}).items() if not v.get('ok')]}

    def snapshot(self, now=None):
        now = now or time.time()
        try:
            self.yolo.poll(now)
        except Exception:                                 # noqa: BLE001  실시간 칸 문제로 상태 응답이 깨지면 안 됨
            pass
        with self.lock:
            return {'recording': self.cur is not None,
                    'current': self._summary(self.cur) if self.cur else None,
                    'last': dict(self.last) if self.last else None,
                    'live': self._live(now)}

    @staticmethod
    def _ros_view(latest, now):
        def pick(topic, keys):
            r = latest.get(topic)
            if not r:
                return None
            v = {k: r.get(k) for k in keys}
            v['age_s'] = round(now - r.get('t', now), 1)
            return v
        return {'amcl': pick('/amcl_pose', ('x', 'y', 'yaw')), 'odom': pick('/odom', ('vx', 'vy', 'wz')),
                'cmd': pick('/cmd_vel', ('vx', 'vy', 'wz'))}

    LOG_MAX = 20000                # 한 회차에서 화면용으로 들고 있는 줄 수 (파일에는 전부 저장)
    LOG_PAGE = 2000                # 한 번에 보내는 줄 수

    def log_since(self, run_id, since):
        """판정 화면 실시간 로그 창: 그 회차 judge_events 줄 중 since 번째부터.
        화면이 아는 회차(run_id)와 다르면 처음부터. 판정 서버 재시작 뒤엔 마지막 회차 파일에서 읽어 옴."""
        with self.lock:
            if self._log_run is None and self.cur is None and self.last:
                rid = self.last['id']
                lines = []
                try:
                    with open(os.path.join(self._dir(rid), 'judge_events.jsonl'), encoding='utf-8') as f:
                        for ln in f:
                            try:
                                lines.append(json.loads(ln))
                            except ValueError:
                                pass
                except OSError:
                    pass
                self._log_run, self._log = rid, lines[-self.LOG_MAX:]
                self._log_base = len(lines) - len(self._log)
            run, base = self._log_run, self._log_base
            total = base + len(self._log)
            try:
                since = int(since)
            except (TypeError, ValueError):
                since = 0
            if run_id != run or not 0 <= since <= total:
                since = 0
            since = max(since, base)                      # 이미 잘라 낸 줄은 건너뜀
            return {'run': run, 'recording': self.cur is not None, 'since': since, 'total': total,
                    'lines': self._log[since - base:since - base + self.LOG_PAGE]}

    def _live(self, now):
        """self.lock 안에서 부름. 판정 화면 아래 칸용."""
        try:
            yolo = self.yolo.snapshot(now)
        except Exception:                                 # noqa: BLE001
            yolo = {}
        robots = {}
        for r in self.robots:
            n = r['name']
            tr = self._topics.get(n)
            if tr is not None:
                with tr.lock:
                    latest = dict(tr.latest)
            else:
                latest = self._ros_frozen.get(n, {})
            robots[n] = {'ros': self._ros_view(latest, now), 'visionai': yolo.get(n)}
        return {'now': round(now, 3), 'robots': robots}

    # --------------------------------------------------------- 시작
    def start(self, now=None):
        with self.lock:
            if self.cur is not None:                      # 이미 기록 중 (중복 시작 무시)
                return self.cur['id']
        now = now or time.time()
        day = kst_str(now, '%Y%m%d')
        ddir = os.path.join(self.runs_dir, day)
        os.makedirs(ddir, exist_ok=True)
        n = 1 + sum(1 for x in os.listdir(ddir) if x.startswith('run_'))
        run_id = f"{day}/run_{n:02d}_{kst_str(now, '%H%M%S')}"
        os.makedirs(self._dir(run_id), exist_ok=False)
        try:
            yolo_off = os.path.getsize(self.yolo_log)
        except OSError:
            yolo_off = None
        run = {'id': run_id, 'number': n, 'status': 'recording',
               'start': {'unix': round(now, 3), 'kst': kst_str(now)}, 'end': None, 'duration_s': None,
               'visionai_offset': yolo_off,
               'robots': [{k: r.get(k) for k in ('name', 'ue_ip', 'domain', 'ssh_port')} for r in self.robots],
               'handoffs': None, 'files': {}}
        with self.lock:
            self._judge_f = open(os.path.join(self._dir(run_id), 'judge_events.jsonl'), 'a', encoding='utf-8')
            self.cur = run
            self._log_run, self._log, self._log_base = run_id, [], 0      # 새 회차 = 로그 창 새로
            self._ros_frozen = {}
        self._write_json(run)
        if self.record_topics:
            threading.Thread(target=self._start_topics, args=(run_id,), daemon=True).start()
        return run_id

    def _start_topics(self, run_id):
        for r in self.robots:
            if r.get('domain') is None:
                continue
            tr = TopicRecorder(r['domain'], os.path.join(self._dir(run_id), f"2-2_ros_{r['name']}.jsonl"))
            try:
                tr.start()
            except Exception as e:                       # noqa: BLE001  rclpy 없음 등 -> 그 파일만 실패
                tr.error = f'start: {e}'[:160]
            with self.lock:
                if self.cur is None or self.cur['id'] != run_id:     # 이미 정지됨
                    tr.stop()
                    continue
                self._topics[r['name']] = tr

    def on_event(self, e):
        """판정 서버 _event 가 부름. 기록 중이면 그 줄을 judge_events.jsonl 에."""
        with self.lock:
            if self._judge_f is not None:
                self._judge_f.write(json.dumps(e, ensure_ascii=False) + '\n')
                self._judge_f.flush()
            if self.cur is not None and self._log_run == self.cur['id']:
                self._log.append(e)
                if len(self._log) > self.LOG_MAX:
                    cut = len(self._log) - self.LOG_MAX
                    del self._log[:cut]
                    self._log_base += cut

    # --------------------------------------------------------- 정지 -> 수집
    def stop(self, now=None):
        now = now or time.time()
        with self.lock:
            run, self.cur = self.cur, None
            topics, self._topics = self._topics, {}
            if self._judge_f is not None:
                self._judge_f.close()
                self._judge_f = None
            if run is not None:
                frozen = {}
                for n, tr in topics.items():              # 정지 직전 위치·속도를 다음 시작까지 화면에 남김
                    with tr.lock:
                        frozen[n] = dict(tr.latest)
                self._ros_frozen = frozen
        if run is None:
            return None
        run['end'] = {'unix': round(now, 3), 'kst': kst_str(now)}
        run['duration_s'] = round(now - run['start']['unix'], 1)
        run['status'] = 'collecting'
        self._write_json(run)
        with self.lock:
            self.last = self._summary(run)
        # ROS 구독 끄기(수 초 걸릴 수 있음)부터 백그라운드 -- 판정 서버 잠금을 붙잡지 않음
        threading.Thread(target=self._finish, args=(run, topics), daemon=True).start()
        return run['id']

    def _finish(self, run, topics):
        for name, tr in topics.items():
            cnt = tr.stop()
            run['files'][f'2-2_ros_{name}.jsonl'] = {'ok': not tr.error, 'lines': cnt, 'error': tr.error or None}
        for r in self.robots:
            fn = f"2-2_ros_{r['name']}.jsonl"
            if fn not in run['files']:
                run['files'][fn] = {'ok': False, 'lines': 0,
                                    'error': 'not recorded' if self.record_topics else 'topic recording off'}
        self._collect_safe(run)

    def _collect_safe(self, run):
        try:
            self.collect(run)
        except Exception as e:                            # noqa: BLE001
            run['status'] = 'partial'
            run['collect_error'] = repr(e)[:200]
            try:
                self._write_json(run)
            except OSError:
                pass
            with self.lock:
                self.last = self._summary(run)
            self.log('run', f"#{run['number']} 수집 오류: {e}"[:200])

    def collect(self, run):
        """로봇 로그·VisionAI 로그·집계·timeline. '다시 수집'도 이 함수 (ROS·판정 파일은 그대로 둠)."""
        d = self._dir(run['id'])
        t0, t1 = run['start']['unix'], run['end']['unix']
        entries = []
        # 2-1 / 3-1 로봇 로그 (로봇에서 구간만 잘라 받음, 읽기만)
        for r in self.robots:
            n = r['name']
            rc, out = self.runner(r.get('ssh_port'), f'python3 - {t0 - ROBOT_MARGIN_S:.3f} {t1 + ROBOT_MARGIN_S:.3f}',
                                  ROBOT_SLICE_SCRIPT, 90)
            if rc == 0:
                lines = out.splitlines()
                full, remote = split_robot_lines(lines)
                for fn, body in ((f'2-1_robot_{n}.log', full), (f'3-1_remote_{n}.log', remote)):
                    with open(os.path.join(d, fn), 'w', encoding='utf-8') as f:
                        f.write(''.join(x + '\n' for x in body))
                    run['files'][fn] = {'ok': True, 'lines': len(body), 'error': None}
                entries += robot_timeline(n, full)
            else:
                for fn in (f'2-1_robot_{n}.log', f'3-1_remote_{n}.log'):
                    run['files'][fn] = {'ok': False, 'lines': 0, 'error': f'robot {n}: {out.strip()[-160:]}'}
        # 3-2 YOLO 서버 접속 기록
        ips = {r['ue_ip']: r['name'] for r in self.robots if r.get('ue_ip')}
        recs = slice_yolo(self.yolo_log, run.get('visionai_offset', run.get('yolo_offset')), t0, t1, ips)
        fn = '3-2_visionai_access.jsonl'
        if recs is None:
            run['files'][fn] = {'ok': False, 'lines': 0, 'error': f'{self.yolo_log} 없음'}
        else:
            with open(os.path.join(d, fn), 'w', encoding='utf-8') as f:
                f.write(''.join(line + '\n' for line, _, _ in recs))
            run['files'][fn] = {'ok': True, 'lines': len(recs), 'error': None}
            entries += yolo_timeline(recs, ips)
        # 판정 이벤트 + 인계 집계
        jpath = os.path.join(d, 'judge_events.jsonl')
        events = []
        if os.path.exists(jpath):
            with open(jpath, encoding='utf-8') as f:
                for ln in f:
                    try:
                        events.append(json.loads(ln))
                    except ValueError:
                        pass
        run['files']['judge_events.jsonl'] = {'ok': True, 'lines': len(events), 'error': None}
        run['handoffs'] = {'attempts': sum(1 for e in events if e.get('event') == 'handoff'),
                           'ok': sum(1 for e in events if e.get('event') == 'handoff_ok'),
                           'fail': sum(1 for e in events if e.get('event') == 'handoff_fail')}
        entries += judge_timeline(events)
        rep = 'handoff_report.txt'
        try:
            with open(jpath, 'rb') as f:
                p = subprocess.run([sys.executable, self.report_tool], stdin=f, capture_output=True, timeout=30,
                                   env={**os.environ, 'PYTHONIOENCODING': 'utf-8'})
            text = p.stdout.decode('utf-8', 'replace') or p.stderr.decode('utf-8', 'replace')
            with open(os.path.join(d, rep), 'w', encoding='utf-8') as f:
                f.write(text)
            run['files'][rep] = {'ok': p.returncode == 0, 'lines': text.count('\n'),
                                 'error': None if p.returncode == 0 else text.strip()[-160:]}
        except (OSError, subprocess.TimeoutExpired) as e:
            run['files'][rep] = {'ok': False, 'lines': 0, 'error': str(e)[:160]}
        # ROS 토픽 (회차 동안 기록된 파일을 읽어 timeline 에)
        for r in self.robots:
            p = os.path.join(d, f"2-2_ros_{r['name']}.jsonl")
            if os.path.exists(p):
                recs_r = []
                with open(p, encoding='utf-8') as f:
                    for ln in f:
                        try:
                            recs_r.append(json.loads(ln))
                        except ValueError:
                            pass
                entries += ros_timeline(r['name'], recs_r)
        # timeline
        with open(os.path.join(d, 'timeline.log'), 'w', encoding='utf-8') as f:
            f.write(f"# 시나리오 3 회차 #{run['number']}  {run['start']['kst']} ~ {run['end']['kst']} (KST)\n")
            f.write(format_timeline(entries))
        run['files']['timeline.log'] = {'ok': True, 'lines': len(entries), 'error': None}
        run['status'] = 'done' if all(v.get('ok') for v in run['files'].values()) else 'partial'
        run['collected_at'] = kst_str(time.time())
        self._write_json(run)
        with self.lock:
            self.last = self._summary(run)
        h = run['handoffs']
        bad = [k for k, v in run['files'].items() if not v.get('ok')]
        self.log('run', f"회차 #{run['number']} 저장됨 ({run['duration_s']} s, 인계 {h['attempts']}회·성공 {h['ok']}회) "
                        f"/home/s3dj/runs/{run['id']}" + (f" — 일부 실패: {', '.join(bad)}" if bad else ''))

    # --------------------------------------------------------- 다시 수집 / 복구 / 내려받기
    def load(self, run_id):
        if not RUN_ID_RE.match(run_id or ''):
            raise ValueError('bad run id')
        with open(os.path.join(self._dir(run_id), 'run.json'), encoding='utf-8') as f:
            return json.load(f)

    def recollect(self, run_id):
        run = self.load(run_id)
        if run.get('end') is None:
            raise ValueError('아직 끝나지 않은 회차')
        run['status'] = 'collecting'
        self._write_json(run)
        with self.lock:
            self.last = self._summary(run)
        threading.Thread(target=self._collect_safe, args=(run,), daemon=True).start()

    def recover(self):
        """판정 서버가 회차 도중 꺼졌다 켜진 경우: 'recording' 인 회차를 비정상 종료로 닫고 수집."""
        found = []
        try:
            days = sorted(os.listdir(self.runs_dir))
        except OSError:
            return found
        latest = None                                      # 재시작 후에도 [회차 로그 받기]가 마지막 회차를 가리키게
        for day in days:
            ddir = os.path.join(self.runs_dir, day)
            if os.path.isdir(ddir):
                for rn in os.listdir(ddir):
                    if RUN_ID_RE.match(f'{day}/{rn}') and os.path.exists(os.path.join(ddir, rn, 'run.json')):
                        k = (day, int(rn.split('_')[1]))
                        if latest is None or k > latest[0]:
                            latest = (k, f'{day}/{rn}')
        if latest is not None:
            try:
                run = self.load(latest[1])
                with self.lock:
                    if self.last is None:
                        self.last = self._summary(run)
            except (OSError, ValueError, KeyError):
                pass
        for day in days:
            ddir = os.path.join(self.runs_dir, day)
            if not os.path.isdir(ddir):
                continue
            for rn in sorted(os.listdir(ddir)):
                rid = f'{day}/{rn}'
                try:
                    run = self.load(rid)
                except (OSError, ValueError):
                    continue
                if run.get('status') not in ('recording', 'collecting'):
                    continue
                if run.get('end') is None:
                    files = [os.path.join(self._dir(rid), x) for x in os.listdir(self._dir(rid))]
                    end = max([os.path.getmtime(x) for x in files] + [run['start']['unix']])
                    run['end'] = {'unix': round(end, 3), 'kst': kst_str(end)}
                    run['duration_s'] = round(end - run['start']['unix'], 1)
                    run['aborted'] = True
                    for r in self.robots:
                        fn = f"2-2_ros_{r['name']}.jsonl"
                        p = os.path.join(self._dir(rid), fn)
                        lines = sum(1 for _ in open(p, encoding='utf-8')) if os.path.exists(p) else 0
                        run['files'][fn] = {'ok': os.path.exists(p), 'lines': lines,
                                            'error': None if os.path.exists(p) else 'not recorded'}
                self.log('run', f"회차 #{run['number']} 비정상 종료(판정 서버 재시작) — 그때까지 수집")
                run['status'] = 'collecting'
                self._write_json(run)
                with self.lock:
                    self.last = self._summary(run)
                found.append(rid)
                threading.Thread(target=self._collect_safe, args=(run,), daemon=True).start()
        return found
