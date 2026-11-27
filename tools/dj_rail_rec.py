# DJ-S3 11-27: 1116 수동 주행 경로 기록 (선배 WMC :8081 /api/state 읽기만). 로봇이 0.2 m 움직일 때마다 점 하나.
import json, math, time, urllib.request, sys
OUT = sys.argv[1]; pts = []; last = None
while True:
    try:
        s = json.load(urllib.request.urlopen("http://127.0.0.1:8081/api/state", timeout=3))
        p = (s.get("robot") or {}).get("pose")
        if p and (last is None or math.hypot(p[0]-last[0], p[1]-last[1]) >= 0.2):
            pts.append([round(p[0], 3), round(p[1], 3), round(p[2], 3), round(time.time(), 1)]); last = p
            json.dump({"robot": "1116", "map": (s.get("map") or {}).get("version"), "points": pts}, open(OUT + ".tmp", "w"))
            import os; os.replace(OUT + ".tmp", OUT)
    except Exception as e:
        pass
    time.sleep(0.2)
