"""DJ 2026-11-27 당진: 판정 서버 답장의 no_forward(문앞 전진 금지)를 로봇이 읽는지."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

requests = pytest.importorskip('requests')
from yolo_detector.s3_link import S3Link  # noqa: E402


class _Coord:
    def __init__(self, reply):
        self.reply = reply
        me = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                n = int(self.headers.get('Content-Length') or 0)
                self.rfile.read(n)
                body = json.dumps(me.reply).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
        self.srv = ThreadingHTTPServer(('127.0.0.1', 0), H)
        self.url = f'http://127.0.0.1:{self.srv.server_address[1]}'
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()


def _wait_ok(link):
    t0 = time.time()
    while time.time() - t0 < 3 and link.command()[2] is False:
        time.sleep(0.05)


def test_no_forward_true_from_coordinator():
    c = _Coord({'mode': 'track', 'hint': None, 'running': True, 'no_forward': True})
    link = S3Link(c.url, '1124', lambda: {}, 20.0, 1.5, 0.5, lambda *a: None)
    _wait_ok(link)
    assert link.command()[0] == 'track' and link.no_forward() is True
    c.reply = {'mode': 'track', 'hint': None, 'running': True, 'no_forward': False}
    time.sleep(0.3)
    assert link.no_forward() is False
    c.srv.shutdown()


def test_no_forward_absent_is_false_like_pangyo():
    # 판교 판정 서버(:8190)는 no_forward 를 안 보낸다 -> 항상 전진 허용 (판교 동작 그대로)
    c = _Coord({'mode': 'track', 'hint': None, 'running': True})
    link = S3Link(c.url, '1124', lambda: {}, 20.0, 1.5, 0.5, lambda *a: None)
    _wait_ok(link)
    assert link.no_forward() is False
    c.srv.shutdown()


def test_no_forward_false_when_link_stale():
    link = S3Link('http://127.0.0.1:9', '1124', lambda: {}, 20.0, 0.3, 0.2, lambda *a: None)
    time.sleep(0.5)
    assert link.no_forward() is False and link.command()[0] == 'passive'
