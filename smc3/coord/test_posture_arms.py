"""11-10 ③ 자세준비 + 팔 차렷(두 팔 7관절 0)·집게 폄 -- 가짜 WMC·가짜 ROS. 로봇에 아무것도 보내지 않는다."""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s3_coord as C  # noqa: E402

ARM_L = {f'arm_l_joint{i}': 0.0 for i in range(1, 8)}
ARM_R_UP = {'arm_r_joint1': 0.16, 'arm_r_joint2': -0.419, 'arm_r_joint3': -0.164, 'arm_r_joint4': -2.367,
            'arm_r_joint5': 1.03, 'arm_r_joint6': 0.376, 'arm_r_joint7': 1.364}
ARM_R_DOWN = {f'arm_r_joint{i}': 0.0 for i in range(1, 8)}
BASE = {'head_joint1': 0.0, 'head_joint2': 0.0, 'lift_joint': -0.05}
# 11-10 실측: 1091 = 오른손 HX5(집게 관절 없음), 1116 = 두 집게
BODY_1091 = {**BASE, **ARM_L, **ARM_R_UP, 'finger_r_joint1': 1.3}
BODY_1116 = {**BASE, **ARM_L, **ARM_R_UP, 'gripper_l_joint1': 0.0, 'gripper_r_joint1': 1.1}


class FakeNav:
    def __init__(self, fail=False):
        self.sent, self.fail = [], fail
        self.state, self.error = 'idle', ''

    def ready(self):
        return False

    def cancel(self):
        pass

    def publish_trajectory(self, topic, names, positions, dt):
        if self.fail:
            raise RuntimeError('받는 쪽 없음')
        self.sent.append((topic, list(names), list(positions), dt))


def make(tmp, params=None):
    cfg = {'robots': {'1091': {'wmc': 'http://127.0.0.1:1', 'zone': 'S3 1091 영역'},
                      '1116': {'wmc': 'http://127.0.0.1:2', 'zone': 'S3 1116 영역'}},
           'params': params or {}, 'runs_dir': os.path.join(tmp, 'runs'), 'record_topics': False,
           'yolo_access_log': os.path.join(tmp, 'none.jsonl')}
    c = C.Coordinator(cfg, os.path.join(tmp, 'logs'))
    c.robots['1091'].state = {'body': dict(BODY_1091)}
    c.robots['1116'].state = {'body': dict(BODY_1116)}
    c.navs = {'1091': FakeNav(), '1116': FakeNav()}
    return c


def run_posture(c, monkeypatch):
    calls = []
    monkeypatch.setattr(C, 'http_json', lambda url, body=None, timeout=2.0: calls.append((url, body)) or {'ok': True})
    return c.posture(), calls


def test_plan_wmc_for_grippers_ros_for_hx5_hand():
    with tempfile.TemporaryDirectory() as tmp:
        c = make(tmp)
        p91, p16 = c.arm_plan(c.robots['1091']), c.arm_plan(c.robots['1116'])
        assert p91['wmc'] == {} and set(p91['ros']) == {'l', 'r'}                 # 1091: 집게 관절 없음 -> 두 팔 ROS
        assert p91['ros']['r'] == ARM_R_DOWN and 'finger_r_joint1' not in str(p91)  # 손가락은 안 건드림
        assert p16['ros'] == {} and p16['wmc']['gripper_r_joint1'] == 0.0 and p16['wmc']['arm_r_joint4'] == 0.0
        assert len(p16['wmc']) == 16


def test_posture_sends_body_and_arms(monkeypatch):
    with tempfile.TemporaryDirectory() as tmp:
        c = make(tmp)
        res, calls = run_posture(c, monkeypatch)
        assert res['ok'], res
        b91 = dict(calls)['http://127.0.0.1:1/api/body']
        b16 = dict(calls)['http://127.0.0.1:2/api/body']
        assert set(b91) == {'lift_joint', 'head_joint1', 'head_joint2'}           # 1091 WMC 에는 팔 안 보냄
        assert b16['arm_r_joint4'] == 0.0 and b16['gripper_r_joint1'] == 0.0 and b16['lift_joint'] == -0.05
        sent = c.navs['1091'].sent
        topics = {t for t, *_ in sent}
        assert topics == {C.Coordinator.ARM_TOPIC['l'], C.Coordinator.ARM_TOPIC['r']}
        r = next(s for s in sent if s[0] == C.Coordinator.ARM_TOPIC['r'])
        assert r[1] == [f'arm_r_joint{i}' for i in range(1, 8)] and r[2] == [0.0] * 7
        assert abs(r[3] - 2.367 / 0.4) < 1e-6                                   # WMC 와 같은 속도 제한
        l = next(s for s in sent if s[0] == C.Coordinator.ARM_TOPIC['l'])
        assert l[3] == 2.0                                                      # 이미 0 -> 최소 2 s
        assert c.navs['1116'].sent == []
        assert res['robots']['1091']['arms'] == ['ROS l 2.0 s', 'ROS r 5.9 s']


def test_posture_ok_needs_arms():
    with tempfile.TemporaryDirectory() as tmp:
        c = make(tmp)
        for r in c.robots.values():
            r.steer_req = 1
            r.report = {'steer_home': {'id': 1, 'status': 'ok'}}
        assert not c.posture_ok(c.robots['1091']) and not c.posture_ok(c.robots['1116'])   # 오른팔 들림
        c.robots['1091'].state['body'].update(ARM_R_DOWN)
        c.robots['1116'].state['body'].update(ARM_R_DOWN)
        assert c.posture_ok(c.robots['1091'])                                   # 1091: 손가락은 조건 아님
        assert not c.posture_ok(c.robots['1116'])                               # 1116: 집게 아직 닫힘
        c.robots['1116'].state['body']['gripper_r_joint1'] = 0.04
        assert c.posture_ok(c.robots['1116']) and c.arms_ok(c.robots['1116'])
        c.robots['1116'].state['body']['arm_l_joint2'] = 0.06                   # 허용 0.05 밖
        assert not c.posture_ok(c.robots['1116'])


def test_ros_failure_reported_but_body_still_sent(monkeypatch):
    with tempfile.TemporaryDirectory() as tmp:
        c = make(tmp)
        c.navs['1091'] = FakeNav(fail=True)
        res, calls = run_posture(c, monkeypatch)
        assert not res['ok'] and 'arm_r' in res['robots']['1091']['error']
        assert res['robots']['1116']['ok'] and len(calls) == 2
        del c.navs['1091']
        res, _ = run_posture(c, monkeypatch)
        assert 'ROS 연결 없음' in res['robots']['1091']['error']


def test_arms_off_by_param_and_refused_while_running(monkeypatch):
    with tempfile.TemporaryDirectory() as tmp:
        c = make(tmp, {'posture_arms': False})
        res, calls = run_posture(c, monkeypatch)
        assert res['ok'] and all(set(b) == {'lift_joint', 'head_joint1', 'head_joint2'} for _, b in calls)
        assert c.navs['1091'].sent == [] and c.arm_targets(c.robots['1116']) == {}
        c.brain.running = True
        res, calls = run_posture(c, monkeypatch)
        assert not res['ok'] and calls == []


def test_snapshot_has_arms_ok():
    with tempfile.TemporaryDirectory() as tmp:
        c = make(tmp)
        s = c.snapshot()
        assert s['robots']['1091']['arms_ok'] is False and s['robots']['1116']['arms_ok'] is False


def test_publish_trajectory_real_ros():
    """컨테이너(rclpy 있음)에서만: 안 쓰는 도메인 77 에서 실제로 보내고 받아 봄. 받는 쪽이 없으면 오류."""
    try:
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from trajectory_msgs.msg import JointTrajectory
    except ImportError:
        return
    import time
    from nav_direct import DirectNav
    nav = DirectNav(77)
    try:
        nav.publish_trajectory('/s3_test/none', ['a'], [0.0], 2.0)
        raise AssertionError('no subscriber must raise')
    except RuntimeError as e:
        assert '받는 쪽 없음' in str(e)
    ctx = Context()
    rclpy.init(context=ctx, domain_id=77)
    node = Node('s3_test_sub', context=ctx)
    got = []
    node.create_subscription(JointTrajectory, '/s3_test/arm', got.append, 10)
    try:
        nav.publish_trajectory('/s3_test/arm', ['arm_r_joint1', 'arm_r_joint2'], [0.0, 0.0], 5.9175)
        end = time.time() + 5
        from rclpy.executors import SingleThreadedExecutor
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node)
        while not got and time.time() < end:
            ex.spin_once(timeout_sec=0.2)
        assert got, 'first message must arrive (publisher waits for the subscriber)'
        m = got[0]
        assert list(m.joint_names) == ['arm_r_joint1', 'arm_r_joint2'] and list(m.points[0].positions) == [0.0, 0.0]
        assert m.points[0].time_from_start.sec == 5 and abs(m.points[0].time_from_start.nanosec - 917500000) < 1000
        assert m.header.stamp.sec == 0
    finally:
        node.destroy_node()
        rclpy.shutdown(context=ctx)
