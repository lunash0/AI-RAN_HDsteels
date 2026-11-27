"""11-10 판정 화면 아래 실시간 칸 (live_board.py + run_recorder snapshot['live']) -- 가짜 데이터만."""
import json
import os
import sys
import tempfile
import threading

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import live_board as L  # noqa: E402
import run_recorder as R  # noqa: E402
from test_run_recorder import ROBOTS, T0, make_env, wait_done, yolo_line  # noqa: E402


def ev(t, kind, det):
    return {'t': t, 'event': kind, 'detail': det}


def test_yolo_stats_tail_window_and_rotation():
    with tempfile.TemporaryDirectory() as tmp:
        p = os.path.join(tmp, 'yolo_access.jsonl')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(yolo_line(T0 - 1, '172.16.1.193') + '\n')        # 시작 전 줄 -> 안 읽음
        ys = L.YoloStats(p, {'172.16.1.193': '1091', '172.16.1.192': '1116'})
        ys.poll(T0)
        assert ys.snapshot(T0)['1091']['rps'] == 0
        with open(p, 'a', encoding='utf-8') as f:
            for i in range(10):
                f.write(yolo_line(T0 + 0.5 + i * 0.1, '172.16.1.193', ms=40) + '\n')
            f.write(yolo_line(T0 + 1.5, '172.16.1.192', status=500, ms=10) + '\n')
            f.write(yolo_line(T0 + 1.5, '172.16.1.193', path='/view/1091') + '\n')   # 화면 조회 -> 제외
            f.write(yolo_line(T0 + 1.5, '172.16.4.211') + '\n')                      # 로봇 아님 -> 제외
            f.write('{"ts": "half a line')                                            # 아직 쓰는 중인 줄
        ys.poll(T0 + 2)
        s = ys.snapshot(T0 + 2)
        assert s['1091'] == {'rps': 5.0, 'ms': 40.0, 'err': 0, 'age_s': 0.6}
        assert s['1116']['err'] == 1 and s['1116']['rps'] == 0.5
        ys.poll(T0 + 2.1)                                                 # 0.5 s 안 -> 다시 안 읽음 (오류 없음)
        s = ys.snapshot(T0 + 10)
        assert s['1091']['rps'] == 0 and s['1091']['ms'] is None and s['1091']['age_s'] == 8.6
        with open(p, 'w', encoding='utf-8') as f:                         # 파일이 새로 만들어짐
            f.write(yolo_line(T0 + 10.5, '172.16.1.193', ms=20) + '\n')
        ys.poll(T0 + 11)
        assert ys.snapshot(T0 + 11)['1091']['ms'] == 20.0


def test_yolo_stats_missing_file():
    ys = L.YoloStats('/nonexistent/yolo.jsonl', {'172.16.1.193': '1091'})
    ys.poll(T0)
    assert ys.snapshot(T0)['1091']['age_s'] is None


class FakeTopics:
    def __init__(self, latest):
        self.latest, self.lock, self.error = latest, threading.Lock(), ''

    def stop(self):
        return 3


def test_recorder_live_snapshot_through_a_run():
    with tempfile.TemporaryDirectory() as tmp:
        rr, yl = make_env(tmp)
        s = rr.snapshot(T0)['live']
        assert set(s) == {'now', 'robots'}
        assert s['robots']['1091']['ros'] == {'amcl': None, 'odom': None, 'cmd': None}
        rr.start(T0)
        rr._topics['1091'] = FakeTopics({
            '/amcl_pose': {'t': T0 + 1, 'topic': '/amcl_pose', 'x': 1.2, 'y': 0.45, 'yaw': 0.2},
            '/odom': {'t': T0 + 1.9, 'topic': '/odom', 'vx': 0.2, 'vy': 0.05, 'wz': 0.1},
            '/cmd_vel': {'t': T0 + 1.95, 'topic': '/cmd_vel', 'vx': 0.25, 'vy': 0.0, 'wz': 0.0}})
        with open(yl, 'a', encoding='utf-8') as f:
            f.write(yolo_line(T0 + 1.5, '172.16.1.193', ms=30) + '\n')
        s = rr.snapshot(T0 + 2)
        json.dumps(s)                                                     # 상태 응답에 그대로 실림
        lv = s['live']
        assert lv['robots']['1091']['ros']['amcl'] == {'x': 1.2, 'y': 0.45, 'yaw': 0.2, 'age_s': 1.0}
        assert lv['robots']['1091']['ros']['cmd']['vx'] == 0.25
        assert lv['robots']['1091']['visionai']['ms'] == 30.0
        assert lv['robots']['1116']['ros']['odom'] is None
        rr.stop(T0 + 10)
        wait_done(rr)
        lv = rr.snapshot(T0 + 20)['live']                                 # 정지 후: 그대로 남음
        assert lv['robots']['1091']['ros']['amcl']['x'] == 1.2
        assert rr.snapshot(T0 + 21)['last']['duration_s'] == 10.0
        rr.start(T0 + 60)                                                 # 다음 회차 = 비움
        assert rr.snapshot(T0 + 61)['live']['robots']['1091']['ros']['amcl'] is None
        rr.stop(T0 + 62)
        wait_done(rr)


def test_log_window_follows_the_run():
    with tempfile.TemporaryDirectory() as tmp:
        rr, _ = make_env(tmp)
        r = rr.log_since(None, 0)
        assert r['run'] is None and r['lines'] == [] and r['total'] == 0
        rr.on_event(ev(T0 - 1, 'precheck', 'not in a run'))              # 회차 밖 -> 창에 안 뜸
        rid = rr.start(T0)
        rr.on_event(ev(T0 + 0.1, 'control', 'scenario STARTED'))
        rr.on_event(ev(T0 + 2, 'handoff', '#1 1091 -> 1116: person at (1, 2) is in the 1116 area'))
        r = rr.log_since(None, 0)                                         # 화면이 모르는 회차 -> 처음부터
        assert r['run'] == rid and r['recording'] and r['since'] == 0 and r['total'] == 2
        assert [e['event'] for e in r['lines']] == ['control', 'handoff']
        rr.on_event(ev(T0 + 3, 'handoff_ok', '#1 1116 found the handed-over person 1.0 s after the handover'))
        r = rr.log_since(rid, 2)                                          # 새 줄만
        assert r['since'] == 2 and [e['event'] for e in r['lines']] == ['handoff_ok']
        assert rr.log_since(rid, 99)['since'] == 0                        # 이상한 번호 -> 처음부터
        assert rr.log_since(rid, 'x')['since'] == 0
        rr.on_event(ev(T0 + 9.9, 'control', 'scenario STOPPED'))
        rr.stop(T0 + 10)
        wait_done(rr)
        rr.on_event(ev(T0 + 11, 'nav', 'after stop'))                     # 정지 후 줄은 안 붙음
        r = rr.log_since(rid, 0)
        assert not r['recording'] and r['total'] == 4 and r['lines'][-1]['detail'] == 'scenario STOPPED'
        with open(os.path.join(tmp, 'runs', rid, 'judge_events.jsonl'), encoding='utf-8') as f:
            assert [json.loads(x) for x in f] == r['lines']               # 창 = 저장 파일 그대로
        # 판정 서버 재시작: 새 RunRecorder 가 마지막 회차 파일에서 읽어 옴
        rr2 = R.RunRecorder(ROBOTS, runs_dir=os.path.join(tmp, 'runs'), yolo_log=rr.yolo_log, record_topics=False,
                            runner=rr.runner, report_tool=rr.report_tool)
        rr2.recover()
        r2 = rr2.log_since(None, 0)
        assert r2['run'] == rid and r2['lines'] == r['lines']
        rid2 = rr.start(T0 + 60)                                          # 다음 회차 = 창 새로
        r = rr.log_since(rid, 4)
        assert r['run'] == rid2 and r['since'] == 0 and r['lines'] == []
        rr.stop(T0 + 61)
        wait_done(rr)


def test_log_window_cap_keeps_numbering():
    with tempfile.TemporaryDirectory() as tmp:
        rr, _ = make_env(tmp)
        rr.LOG_MAX, rr.LOG_PAGE = 5, 3
        rid = rr.start(T0)
        for i in range(8):
            rr.on_event(ev(T0 + i, 'mode', f'line {i}'))
        r = rr.log_since(rid, 0)                                          # 앞 3줄은 잘림 -> 3번부터, 한 번에 3줄
        assert r['total'] == 8 and r['since'] == 3 and [e['detail'] for e in r['lines']] == ['line 3', 'line 4', 'line 5']
        r = rr.log_since(rid, 6)
        assert [e['detail'] for e in r['lines']] == ['line 6', 'line 7']
        assert rr.log_since(rid, 8)['lines'] == []
        rr.stop(T0 + 9)
        wait_done(rr)


def test_snapshot_survives_broken_yolo_stats():
    with tempfile.TemporaryDirectory() as tmp:
        rr, _ = make_env(tmp)

        class Boom:
            def poll(self, now):
                raise RuntimeError('x')

            def snapshot(self, now):
                raise RuntimeError('x')
        rr.yolo = Boom()
        s = rr.snapshot(T0)
        assert s['live']['robots']['1091']['visionai'] is None and s['recording'] is False


def test_robots_without_ue_ip():
    rr = R.RunRecorder([{'name': 'a', 'ssh_port': 1, 'domain': None}], runs_dir='/nonexistent', record_topics=False)
    assert rr.snapshot(T0)['live']['robots']['a']['visionai'] is None
    assert ROBOTS[0]['name'] == '1091'
