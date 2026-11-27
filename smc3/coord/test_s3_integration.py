"""Scenario 3 -> senior WMC integration (2026-10-16): pose-jump guard + skill command string. No network."""
import json, os, shlex, sys, tempfile, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import s3_coord as C
import time as _REAL


def make(calls):
    cfg = {'robots': {'1091': {'wmc': 'http://x:8080', 'zone': 'S3 1091 영역'},
                      '1116': {'wmc': 'http://x:8081', 'zone': 'S3 1116 영역'}}}
    co = C.Coordinator(cfg, tempfile.mkdtemp())

    def fake(url, body=None, timeout=2.0):
        calls.append((url, body))
        if url.endswith('/api/nav/auto_localize'):
            return {'confident': True, 'pose': [1.05, 2.0, 0.1], 'moved': 0.05, 'turned_deg': 3.0, 'score': 0.8}
        return {'ok': True}
    C.http_json = fake
    C.time = type('T', (), {'sleep': staticmethod(lambda s: None), 'time': staticmethod(_REAL.time),
                            'monotonic': staticmethod(_REAL.monotonic), 'strftime': staticmethod(_REAL.strftime)})
    co.brain.running = True
    return co


def test_jump_with_lost_localisation_reseeds_then_small_autoloc():
    calls = []
    co = make(calls)
    r = co.robots['1091']
    t = 1000.0
    for i in range(6):                                   # good, slowly moving
        r.state = {'pose': [1.0 + 0.05 * i, 2.0, 0.1], 'loc': 0.8}
        co._jump_check(r, t + 0.5 * i)
    r.state = {'pose': [40.0, -30.0, 2.0], 'loc': 0.05}  # AMCL thrown away
    co._jump_check(r, t + 3.0)
    end = _REAL.monotonic() + 2.0
    while r.reloc and _REAL.monotonic() < end:
        _REAL.sleep(0.01)
    urls = [u for u, _ in calls]
    assert urls[0].endswith('/api/nav/initialpose') and calls[0][1]['x'] <= 1.25, calls
    assert urls[1].endswith('/api/nav/auto_localize') and calls[1][1] == {'apply': False}
    assert urls[2].endswith('/api/nav/initialpose') and calls[2][1]['x'] == 1.05
    assert not r.reloc


def test_big_correction_with_good_localisation_is_not_a_jump():
    calls = []
    co = make(calls)
    r = co.robots['1116']
    r.state = {'pose': [0.0, 0.0, 0.0], 'loc': 0.5}
    co._jump_check(r, 10.0)
    r.state = {'pose': [2.0, 0.0, 0.0], 'loc': 0.8}      # AMCL corrected itself and is confident
    co._jump_check(r, 10.5)
    _REAL.sleep(0.05)
    assert calls == [] and not r.reloc


def test_not_running_does_nothing():
    calls = []
    co = make(calls)
    co.brain.running = False
    r = co.robots['1091']
    r.state = {'pose': [0.0, 0.0, 0.0], 'loc': 0.8}
    co._jump_check(r, 1.0)
    r.state = {'pose': [9.0, 9.0, 0.0], 'loc': 0.0}
    co._jump_check(r, 1.5)
    _REAL.sleep(0.05)
    assert calls == []


def test_skill_command_survives_senior_format_and_shlex():
    skill = json.load(open(os.path.join(os.path.dirname(__file__), 's3_skill.json'), encoding='utf-8'))
    fmt = {'instruction': '', 'endpoint': '', 'station': '', 'skill': skill['id'], 'timeout_s': 1.0}
    argv = [a.format(**fmt) for a in shlex.split(skill['command'])]   # exactly what skills._run_command does
    assert argv[:3] == ['python3', '-u', '-c']
    compile(argv[3], 'skill', 'exec')
    assert skill['type'] == 'command' and skill['hold_base'] is False


if __name__ == '__main__':
    n = 0
    for k, f in sorted(globals().items()):
        if k.startswith('test_'):
            f(); n += 1; print('ok', k)
    print(n, 'passed')
