"""Scenario 3 robot side (2026-10-14): hint selection and the coordinator link."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from yolo_detector import lidar_follow as LF


def test_nearest_to_hint_picks_closest_within_gate():
    xys = [(3.0, 1.0), None, (2.0, -0.2), (2.1, 0.1)]
    assert LF.nearest_to_hint(xys, (2.0, 0.0), 1.5) == 3      # 0.14 m vs 0.20 m
    assert LF.nearest_to_hint(xys, (2.0, -0.25), 1.5) == 2


def test_nearest_to_hint_none_outside_gate():
    assert LF.nearest_to_hint([(5.0, 5.0)], (0.0, 0.0), 1.5) is None
    assert LF.nearest_to_hint([None, None], (0.0, 0.0), 1.5) is None


requests = pytest.importorskip('requests')
from yolo_detector.s3_link import S3Link  # noqa: E402


class _Coord:
    def __init__(self):
        self.mode = 'track'
        self.reports = []
        me = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                n = int(self.headers.get('Content-Length') or 0)
                me.reports.append(json.loads(self.rfile.read(n)))
                body = json.dumps({'mode': me.mode, 'hint': [1.0, 0.5], 'running': True}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
        self.srv = ThreadingHTTPServer(('127.0.0.1', 0), H)
        self.url = f'http://127.0.0.1:{self.srv.server_address[1]}'
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()


def test_link_reports_and_gets_command():
    c = _Coord()
    link = S3Link(c.url, '9999', lambda: {'state': 'S3_PASSIVE'}, 20.0, 1.5, 0.5, lambda *a: None)
    t0 = time.time()
    while time.time() - t0 < 3 and link.command()[2] is False:
        time.sleep(0.05)
    mode, hint, ok = link.command()
    assert ok and mode == 'track' and hint == [1.0, 0.5]
    assert c.reports and c.reports[0]['robot'] == '9999'
    c.srv.shutdown()


def test_link_goes_passive_when_coordinator_dies():
    c = _Coord()
    link = S3Link(c.url, '9999', lambda: {}, 20.0, 0.6, 0.3, lambda *a: None)
    t0 = time.time()
    while time.time() - t0 < 3 and not link.command()[2]:
        time.sleep(0.05)
    c.srv.shutdown()
    c.srv.server_close()
    time.sleep(1.2)
    mode, hint, ok = link.command()
    assert not ok and mode == 'passive' and hint is None


def test_link_never_up_is_passive():
    link = S3Link('http://127.0.0.1:9', '9999', lambda: {}, 20.0, 0.5, 0.2, lambda *a: None)
    time.sleep(0.3)
    assert link.command() == ('passive', None, False)
