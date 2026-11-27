"""11-10 회차 기록 (run_recorder.py) -- 가짜 로그·가짜 ssh 로 시험. 로봇·ROS 에 접속하지 않는다."""
import json
import os
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_recorder as R  # noqa: E402

T0 = 1794200000.0          # 2026-11-09 KST


def rline(t, msg, lvl='INFO'):
    return f'[base_scanner-1] [{lvl}] [{t:.9f}] [base_scanner]: {msg}'


ROBOTS = [{'name': '1091', 'ssh_port': 22091, 'domain': 31, 'ue_ip': '172.16.1.193'},
          {'name': '1116', 'ssh_port': 22116, 'domain': 32, 'ue_ip': '172.16.1.192'}]


def yolo_line(t, ip, path='/detect', status=200, ms=30):
    import datetime
    ts = datetime.datetime.fromtimestamp(t, datetime.timezone.utc).isoformat(timespec='milliseconds')
    return json.dumps({'ts': ts, 'client': ip, 'method': 'POST', 'path': path, 'status': status, 'ms': ms, 'error': None})


class FakeSSH:
    """로봇 쪽 잘라내기 스크립트를 실제로 로컬에서 돌림 (가짜 로그 폴더 대상)."""
    def __init__(self, logdirs, fail=()):
        self.logdirs, self.fail, self.calls = logdirs, set(fail), []

    def __call__(self, port, cmd, stdin, timeout):
        self.calls.append((port, cmd))
        name = {22091: '1091', 22116: '1116'}[port]
        if name in self.fail:
            return 255, 'ssh: connect to host localhost port 22116: Connection refused'
        args = cmd.split()[2:]                       # 'python3 - t0 t1'
        p = subprocess.run([sys.executable, '-', *args, self.logdirs[name]], input=stdin,
                           capture_output=True, text=True, encoding='utf-8')
        return p.returncode, p.stdout if p.returncode == 0 else p.stderr


def make_env(tmp, fail=()):
    logdirs = {}
    for n in ('1091', '1116'):
        d = os.path.join(tmp, f'robot_{n}')
        os.makedirs(d)
        logdirs[n] = d
        with open(os.path.join(d, 's3_button_20261109_120000.log'), 'w', encoding='utf-8') as f:
            f.write(rline(T0 - 50, 'before the run') + '\n')
            f.write(rline(T0 + 1, f'DETECT person x1 leftmost conf=0.95 id=1 ({n})') + '\n')
            f.write(rline(T0 + 2, 'REMOTE 13.9 FPS rtt=91ms infer=18.5ms inflight=3 ok=50 err=0 stale=2 dropped=4 sent=1.1MB') + '\n')
            f.write('[04:35:28] S3 SUPERVISOR: base_scanner exited (rc=0) -- restart #1 in 4 s\n')
            f.write(rline(T0 + 3, 'REMOTE DETECTOR DOWN (timeout) -- FALLING BACK TO LOCAL YOLO (switch #1)', 'ERROR') + '\n')
            f.write(rline(T0 + 999, 'after the run') + '\n')
        os.utime(os.path.join(d, 's3_button_20261109_120000.log'), (T0 + 5, T0 + 5))
        old = os.path.join(d, 's3_run_20261108_000000.log')           # 회차 전에 끝난 옛 파일 -> 제외
        with open(old, 'w', encoding='utf-8') as f:
            f.write(rline(T0 + 2, 'stale file line must not appear') + '\n')
        os.utime(old, (T0 - 3600, T0 - 3600))
    yl = os.path.join(tmp, 'yolo_access.jsonl')
    with open(yl, 'w', encoding='utf-8') as f:
        f.write(yolo_line(T0 - 100, '172.16.1.193') + '\n')
    rr = R.RunRecorder(ROBOTS, runs_dir=os.path.join(tmp, 'runs'), yolo_log=yl, record_topics=False,
                       runner=FakeSSH(logdirs, fail), report_tool=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                                               's3_handoff_report.py'))
    return rr, yl


def wait_done(rr, s=20.0):
    t = time.time()
    while time.time() - t < s:
        last = rr.snapshot()['last']
        if last and last['status'] in ('done', 'partial'):
            return last
        time.sleep(0.05)
    raise AssertionError('collection did not finish')


def run_cycle(tmp, fail=()):
    rr, yl = make_env(tmp, fail)
    rid = rr.start(T0)
    with open(yl, 'a', encoding='utf-8') as f:            # 회차 동안 쌓인 YOLO 줄
        f.write(yolo_line(T0 + 1.2, '172.16.1.193') + '\n')
        f.write(yolo_line(T0 + 1.6, '172.16.1.193', ms=50) + '\n')
        f.write(yolo_line(T0 + 1.7, '172.16.1.192', status=500) + '\n')
        f.write(yolo_line(T0 + 1.8, '172.16.4.211', path='/view/1091') + '\n')   # 화면 조회 -> 제외
        f.write(yolo_line(T0 + 2.5, '172.16.4.211', path='/detect') + '\n')       # 로봇 아님 -> 제외
    rr.on_event({'t': T0 + 0.1, 'event': 'control', 'detail': 'scenario STARTED'})
    rr.on_event({'t': T0 + 2.0, 'event': 'handoff', 'detail': '#1 1091 -> 1116: person at (1, 2) is in the 1116 area'})
    rr.on_event({'t': T0 + 4.0, 'event': 'handoff_ok', 'detail': '#1 1116 found the handed-over person 2.0 s after the handover'})
    rr.on_event({'t': T0 + 9.9, 'event': 'control', 'detail': 'scenario STOPPED'})
    rr.stop(T0 + 10)
    rr.on_event({'t': T0 + 11, 'event': 'nav', 'detail': 'after stop -> not recorded'})
    return rr, rid, wait_done(rr)


def test_folder_name_and_numbering():
    with tempfile.TemporaryDirectory() as tmp:
        rr, _ = make_env(tmp)
        a = rr.start(T0)
        rr.stop(T0 + 1)
        wait_done(rr)
        b = rr.start(T0 + 60)
        assert a == '20261109/run_01_' + R.kst_str(T0, '%H%M%S')
        assert b.startswith('20261109/run_02_')
        assert rr.start(T0 + 61) == b                    # 기록 중 다시 시작해도 같은 회차
        rr.stop(T0 + 62)
        wait_done(rr)


def test_full_cycle_files_and_contents():
    with tempfile.TemporaryDirectory() as tmp:
        rr, rid, last = run_cycle(tmp)
        d = os.path.join(tmp, 'runs', rid)
        names = sorted(os.listdir(d))
        for fn in ('run.json', '2-1_robot_1091.log', '2-1_robot_1116.log', '3-1_remote_1091.log', '3-1_remote_1116.log',
                   '3-2_visionai_access.jsonl', 'judge_events.jsonl', 'handoff_report.txt', 'timeline.log'):
            assert fn in names, fn
        rob = open(os.path.join(d, '2-1_robot_1091.log'), encoding='utf-8').read()
        assert 'DETECT person' in rob and 'S3 SUPERVISOR' in rob
        assert 'before the run' not in rob and 'after the run' not in rob and 'stale file' not in rob
        rem = open(os.path.join(d, '3-1_remote_1091.log'), encoding='utf-8').read().splitlines()
        assert len(rem) == 2 and 'REMOTE 13.9 FPS' in rem[0] and 'FALLING BACK' in rem[1]
        yl = open(os.path.join(d, '3-2_visionai_access.jsonl'), encoding='utf-8').read().splitlines()
        assert len(yl) == 3 and all('/detect' in x for x in yl) and not any('172.16.4.211' in x for x in yl)
        ev = [json.loads(x) for x in open(os.path.join(d, 'judge_events.jsonl'), encoding='utf-8')]
        assert [e['event'] for e in ev] == ['control', 'handoff', 'handoff_ok', 'control']
        run = json.load(open(os.path.join(d, 'run.json'), encoding='utf-8'))
        assert run['handoffs'] == {'attempts': 1, 'ok': 1, 'fail': 0}
        assert run['duration_s'] == 10.0 and run['start']['kst'].startswith('2026-11-09')
        # ROS 기록을 끈 시험이라 2-2 만 실패 -> partial
        assert last['status'] == 'partial' and set(last['failed']) == {'2-2_ros_1091.jsonl', '2-2_ros_1116.jsonl'}
        rep = open(os.path.join(d, 'handoff_report.txt'), encoding='utf-8').read()
        assert '성공' in rep


def test_timeline_format_and_summaries():
    with tempfile.TemporaryDirectory() as tmp:
        rr, rid, _ = run_cycle(tmp)
        tl = open(os.path.join(tmp, 'runs', rid, 'timeline.log'), encoding='utf-8').read().splitlines()
        assert tl[0].startswith('# 시나리오 3 회차 #1')
        body = tl[1:]
        times = [x[:12] for x in body]
        assert times == sorted(times)                                  # KST 시각 순
        assert any('[REMOTE 1091  ]  REMOTE 13.9 FPS' in x for x in body)         # 꼬리표 폭 13 고정
        assert any('[ROBOT 1116   ]  DETECT person' in x for x in body)
        assert any('[ROBOT 1091   ]  [04:35:28] S3 SUPERVISOR' in x for x in body)  # 시각 없는 줄은 앞 줄 시각
        assert any('[JUDGE        ]  handoff #1 1091 -> 1116' in x for x in body)
        sup = next(x for x in body if '[ROBOT 1091   ]  [04:35:28]' in x)
        rem = next(x for x in body if '[REMOTE 1091  ]  REMOTE 13.9' in x)
        assert sup[:12] == rem[:12]
        yolo = [x for x in body if '[VisionAI 1091' in x]
        assert yolo == [yolo[0]] and '2 req/s avg 40ms' in yolo[0]      # 1초 1줄 요약
        assert any('[VisionAI 1116' in x and 'err 1' in x for x in body)


def test_ros_timeline_odom_one_per_second():
    recs = [{'t': T0 + 0.1 * i, 'topic': '/odom', 'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'vx': 0.01 * i, 'vy': 0.0, 'wz': 0.0}
            for i in range(25)]
    recs.append({'t': T0 + 0.5, 'topic': '/cmd_vel', 'vx': 0.04, 'vy': 0.0, 'wz': 0.1})
    recs.append({'t': T0 + 0.6, 'topic': '/amcl_pose', 'x': 1.0, 'y': 2.0, 'yaw': 0.5})
    out = R.ros_timeline('1091', recs)
    odom = [e for e in out if e[2].startswith('/odom')]
    assert len(odom) == 3                                              # 0.0~2.4 s -> 3 초
    assert odom[0][2].startswith('/odom vx=+0.090')                     # 그 초의 마지막 값
    assert any(e[2].startswith('/cmd_vel vx=+0.040') for e in out)
    assert any(e[2].startswith('/amcl_pose x=1.00') for e in out)


def test_robot_unreachable_is_partial_and_recollect():
    with tempfile.TemporaryDirectory() as tmp:
        rr, rid, last = run_cycle(tmp, fail=('1116',))
        assert last['status'] == 'partial' and '2-1_robot_1116.log' in last['failed']
        run = json.load(open(os.path.join(tmp, 'runs', rid, 'run.json'), encoding='utf-8'))
        assert 'Connection refused' in run['files']['2-1_robot_1116.log']['error']
        assert run['files']['2-1_robot_1091.log']['ok']
        rr.runner.fail.clear()                                         # 로봇이 다시 붙음
        rr.recollect(rid)
        last = wait_done(rr)
        run = json.load(open(os.path.join(tmp, 'runs', rid, 'run.json'), encoding='utf-8'))
        assert run['files']['2-1_robot_1116.log']['ok']
        assert os.path.getsize(os.path.join(tmp, 'runs', rid, 'judge_events.jsonl')) > 0   # 판정 기록은 그대로


def test_bad_ids():
    with tempfile.TemporaryDirectory() as tmp:
        rr, rid, _ = run_cycle(tmp)
        for bad in ('../etc', '20261109/../../x', '', '20261109/run_01_1200'):
            try:
                rr.recollect(bad)
                raise AssertionError(bad)
            except ValueError:
                pass


def test_recover_aborted_run_and_latest():
    with tempfile.TemporaryDirectory() as tmp:
        rr, _ = make_env(tmp)
        rid = rr.start(T0)
        rr.on_event({'t': T0 + 1, 'event': 'control', 'detail': 'scenario STARTED'})
        jf = os.path.join(tmp, 'runs', rid, 'judge_events.jsonl')
        rr._judge_f.close()                                # 판정 서버가 갑자기 꺼짐
        os.utime(jf, (T0 + 6, T0 + 6))
        os.utime(os.path.join(tmp, 'runs', rid, 'run.json'), (T0 + 1, T0 + 1))
        rr2 = R.RunRecorder(ROBOTS, runs_dir=rr.runs_dir, yolo_log=rr.yolo_log, record_topics=False,
                            runner=rr.runner, report_tool=rr.report_tool)
        assert rr2.recover() == [rid]
        last = wait_done(rr2)
        run = json.load(open(os.path.join(tmp, 'runs', rid, 'run.json'), encoding='utf-8'))
        assert run['aborted'] and run['end']['unix'] == T0 + 6 and last['id'] == rid
        rr3 = R.RunRecorder(ROBOTS, runs_dir=rr.runs_dir, yolo_log=rr.yolo_log, record_topics=False, runner=rr.runner)
        assert rr3.recover() == [] and rr3.snapshot()['last']['id'] == rid      # 끝난 회차는 그대로, 마지막 회차 기억


def test_missing_yolo_log_is_reported():
    with tempfile.TemporaryDirectory() as tmp:
        rr, yl = make_env(tmp)
        rr.yolo_log = os.path.join(tmp, 'nope.jsonl')
        rr.start(T0)
        rr.stop(T0 + 1)
        last = wait_done(rr)
        assert '3-2_visionai_access.jsonl' in last['failed']


def test_coordinator_start_stop_records_a_run():
    """판정 서버 control(running) 이 회차를 열고 닫는지. Nav2·ROS 없이 (record_topics=False)."""
    import s3_coord as C
    with tempfile.TemporaryDirectory() as tmp:
        env, yl = make_env(tmp)
        cfg = {'robots': {'1091': {'wmc': 'http://127.0.0.1:1', 'zone': 'S3 1091 영역', 'ssh_port': 22091, 'ue_ip': '172.16.1.193'},
                          '1116': {'wmc': 'http://127.0.0.1:2', 'zone': 'S3 1116 영역', 'ssh_port': 22116, 'ue_ip': '172.16.1.192'}},
               'params': {}, 'runs_dir': os.path.join(tmp, 'runs'), 'yolo_access_log': yl, 'record_topics': False}
        c = C.Coordinator(cfg, os.path.join(tmp, 'logs'))
        c.recorder.runner = env.runner
        c.recorder.report_tool = env.report_tool
        assert c.snapshot()['runs']['recording'] is False
        c.control({'running': True})
        snap = c.snapshot()
        assert snap['running'] and snap['runs']['recording'] and snap['runs']['current']['number'] == 1
        c.control({'running': True})                               # 이미 실행 중 -> 새 회차 안 생김
        c.control({'running': False})
        last = wait_done(c.recorder)
        ev = [json.loads(x) for x in open(os.path.join(tmp, 'runs', last['id'], 'judge_events.jsonl'), encoding='utf-8')]
        kinds = [(e['event'], e['detail'][:18]) for e in ev]
        assert ('control', 'scenario STARTED') in kinds and ('control', 'scenario STOPPED') in kinds
        assert len(os.listdir(os.path.join(tmp, 'runs', last['id'][:8]))) == 1
        assert not c.snapshot()['runs']['recording'] and c.snapshot()['runs']['last']['id'] == last['id']


def test_remote_lines_old_and_new_wording():
    """11-10: 로봇 문구 YOLO -> VisionAI. 둘 다 3-1 성능 줄로 분류."""
    for msg in ('YOLO 4.4 FPS (frames_in=10)', 'VisionAI 4.4 FPS (frames_in=10)',
                'REMOTE DETECTOR DOWN (x) -- FALLING BACK TO LOCAL VisionAI (switch #1)',
                'REMOTE DETECTOR BACK -- switching to server VisionAI (switch #1)'):
        _, rem = R.split_robot_lines([rline(T0, msg)])
        assert len(rem) == 1, msg
    _, rem = R.split_robot_lines([rline(T0, 'loading VisionAI model (local)')])
    assert rem == []
