"""11-09 robot_remote (판정 화면 ⓪ 점검 / ① 추적 켜기) -- 가짜 ssh runner 로 시험. 로봇에 접속하지 않는다."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import robot_remote as R  # noqa: E402


def wait(rm, s=5.0):
    t0 = time.time()
    while rm.snapshot()['busy'] and time.time() - t0 < s:
        time.sleep(0.02)


class Fake:
    def __init__(self, host='ffw-SNPR48A1091', sup='0', ct='', start_rc=0, tails=()):
        self.host, self.sup, self.ct, self.start_rc = host, sup, ct, start_rc
        self.tails = list(tails)
        self.calls = []

    def __call__(self, cmd, timeout):
        self.calls.append(cmd)
        if cmd == R.STATUS_CMD:
            return 0, f'HOST={self.host}\nSUP={self.sup}\nCT={self.ct}\n'
        if cmd == R.START_CMD:
            return self.start_rc, 'logs/s3_button_20261109_120000.log\n'
        if cmd == R.STOP_CMD:
            return 0, 'scenario-3 base_scanner stopped (auto-restart off)\n'
        if cmd == R.TAIL_CMD:
            return 0, self.tails.pop(0) if self.tails else ''
        return 1, 'unexpected'


def test_parse_and_host_match():
    st = R.parse_status('HOST=ffw-SNPR48A1116\nSUP=1\nCT=Up 3 minutes\n')
    assert st == {'host': 'ffw-SNPR48A1116', 'supervisor': True, 'container': 'Up 3 minutes'}
    assert R.host_matches('1116', 'ffw-SNPR48A1116')
    assert not R.host_matches('1091', 'ffw-SNPR48A1116')
    assert not R.host_matches('1091', None)


def test_ssh_argv_uses_key_and_batchmode():
    a = R.ssh_argv(22091, 'true')
    assert a[0] == 'ssh' and '-p' in a and '22091' in a and 'BatchMode=yes' in a and a[-1] == 'true'
    assert a[-2] == 'robotis@localhost'


def test_check_ok_and_wrong_robot():
    rm = R.RobotRemote('1091', 22091, runner=Fake())
    assert rm.check_sync() and rm.snapshot()['status'] == 'ok'
    rm2 = R.RobotRemote('1091', 22091, runner=Fake(host='ffw-SNPR48A1116'))
    assert not rm2.check_sync() and rm2.snapshot()['status'] == 'fail'


def test_start_never_runs_on_wrong_robot(monkeypatch):
    monkeypatch.setattr(R.time, 'sleep', lambda s: None)
    f = Fake(host='ffw-SNPR48A1116')
    rm = R.RobotRemote('1091', 22091, runner=f)
    rm.start(lambda: False)
    wait(rm)
    assert R.START_CMD not in f.calls and rm.snapshot()['status'] == 'fail'


def test_start_ok_when_report_arrives(monkeypatch):
    monkeypatch.setattr(R.time, 'sleep', lambda s: None)
    f = Fake(tails=['── checking the robot', '  robot is ready.'])
    seen = iter([False, True])
    rm = R.RobotRemote('1091', 22091, runner=f)
    rm.start(lambda: next(seen, True))
    wait(rm)
    assert R.START_CMD in f.calls and rm.snapshot()['status'] == 'ok'


def test_start_fail_when_robot_not_ready(monkeypatch):
    monkeypatch.setattr(R.time, 'sleep', lambda s: None)
    f = Fake(tails=['  [FAIL] ffw_sg2_base  is not active\n  ROBOT NOT READY -- not starting.'])
    rm = R.RobotRemote('1091', 22091, runner=f)
    rm.start(lambda: False)
    wait(rm)
    s = rm.snapshot()
    assert s['status'] == 'fail' and 'ROBOT NOT READY' in s['log_tail']


def test_start_skips_when_already_running():
    f = Fake(sup='1', ct='Up 5 minutes')
    rm = R.RobotRemote('1091', 22091, runner=f)
    rm.start(lambda: True)
    wait(rm)
    assert R.START_CMD not in f.calls and rm.snapshot()['status'] == 'ok'


def test_stop_and_busy_guard():
    f = Fake()
    rm = R.RobotRemote('1091', 22091, runner=f)
    rm.busy = True
    assert rm.stop() is False                 # 다른 동작 중이면 받지 않음
    rm.busy = False
    assert rm.stop() is True
    wait(rm)
    assert R.STOP_CMD in f.calls and rm.snapshot()['status'] == 'ok'
