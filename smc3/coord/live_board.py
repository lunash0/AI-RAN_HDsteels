"""시나리오 3 판정 화면 아래 '로봇 실시간' 표 (2026-11-10).

  YoloStats     smc3 사람 인식(VisionAI) 서버 접속 로그(visionai_person_access.jsonl)의 새 줄만 읽어 로봇별 초당 요청·평균 ms

판정 로직과 무관하다 (읽기·집계만). 표준 라이브러리만.
"""
import collections
import datetime
import json
import os
import threading


class YoloStats:
    """visionai_person_access.jsonl 을 끝에서부터 따라 읽음 (처음엔 파일 끝으로 건너뜀 -> 옛 줄은 안 읽음).
    poll() 은 최소 0.5 s 간격, 한 번에 최대 MAX_READ 바이트."""

    MAX_READ = 2 * 1024 * 1024
    WINDOW_S = 2.0                     # 초당 요청·평균 ms 를 계산하는 구간 (0.5 s 마다 숫자가 튀지 않게)
    KEEP_S = 10.0

    def __init__(self, path, ip_names):
        self.path, self.ip_names = path, dict(ip_names)
        self.off = None
        self.last_poll = 0.0
        self.recs = {n: collections.deque() for n in self.ip_names.values()}   # (t, ms, ok)
        self.last_seen = {n: None for n in self.ip_names.values()}
        self.lock = threading.Lock()

    def poll(self, now):
        with self.lock:
            if now - self.last_poll < 0.5:
                return
            self.last_poll = now
            try:
                size = os.path.getsize(self.path)
            except OSError:
                return
            if self.off is None or size < self.off:           # 처음 / 파일이 새로 만들어짐
                self.off = size if self.off is None else 0
            if size == self.off:
                self._trim(now)
                return
            try:
                with open(self.path, 'rb') as f:
                    f.seek(self.off)
                    data = f.read(self.MAX_READ)
            except OSError:
                return
            cut = data.rfind(b'\n') + 1                         # 마지막 완성된 줄까지만
            self.off += cut
            for raw in data[:cut].splitlines():
                try:
                    d = json.loads(raw)
                except ValueError:
                    continue
                name = self.ip_names.get(d.get('client'))
                if name is None or d.get('path') != '/detect':
                    continue
                try:
                    t = datetime.datetime.fromisoformat(d['ts']).timestamp()
                except (KeyError, ValueError, TypeError):
                    continue
                self.recs[name].append((t, float(d.get('ms') or 0), d.get('status') == 200))
                if self.last_seen[name] is None or t > self.last_seen[name]:
                    self.last_seen[name] = t
            self._trim(now)

    def _trim(self, now):
        for q in self.recs.values():
            while q and q[0][0] < now - self.KEEP_S:
                q.popleft()

    def snapshot(self, now):
        out = {}
        with self.lock:
            for n, q in self.recs.items():
                w = [r for r in q if now - self.WINDOW_S <= r[0] <= now + 1.0]
                ls = self.last_seen[n]
                out[n] = {'rps': round(len(w) / self.WINDOW_S, 1),
                          'ms': round(sum(r[1] for r in w) / len(w), 1) if w else None,
                          'err': sum(1 for r in w if not r[2]),
                          'age_s': round(now - ls, 1) if ls is not None else None}
        return out
