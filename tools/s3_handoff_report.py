"""시나리오 3 판정 로그(s3_coord_YYYYMMDD.jsonl)에서 인계 시도별 결과를 표로 뽑는다. 노트북에서 실행(원격 쓰기 없음).

사용 (Git Bash):
  ssh SMC3 "cat /home/s3/coord/logs/s3_coord_20261020.jsonl" | python tools/s3_handoff_report.py
  ssh SMC3 "cat /home/s3/coord/logs/s3_coord_20261020.jsonl" | python tools/s3_handoff_report.py --from 14:50 --to 15:10 --csv out.csv

판정(팀 합의용 제안):
  성공 = handoff 이벤트 뒤, 받은 로봇이 'acquire -> track (found the handed-over person)' 에 도달
  실패 = 받은 로봇이 'did not find the handed-over person in 30 s' 로 해제되거나, 다음 handoff/정지 전까지 track 이 없음
  인계 소요 = handoff 시각 → 받은 로봇 track 시작 시각
※ 사람이 들어왔는데 handoff 자체가 안 일어난 시도는 로그에 안 남는다 → 현장 시도 기록표와 맞춰 실패로 센다.
"""
import argparse
import csv
import datetime
import json
import re
import sys

KST = datetime.timezone(datetime.timedelta(hours=9))
RE_HO = re.compile(r"#(\d+) (\d+) -> (\d+): person at \(([-\d.]+), ([-\d.]+)\)")


def hhmm(s):
    h, m = s.split(":")[:2]
    return int(h) * 60 + int(m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--from", dest="t0", help="KST HH:MM 부터")
    ap.add_argument("--to", dest="t1", help="KST HH:MM 까지")
    ap.add_argument("--csv", help="결과 CSV 저장 경로")
    a = ap.parse_args()

    ev = []
    for line in sys.stdin.buffer.read().decode("utf-8", "replace").splitlines():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        t = datetime.datetime.fromtimestamp(d.get("t", 0), KST)
        mins = t.hour * 60 + t.minute
        if a.t0 and mins < hhmm(a.t0) or a.t1 and mins > hhmm(a.t1):
            continue
        ev.append((t, d.get("event", ""), d.get("detail", "")))

    rows = []
    for i, (t, kind, det) in enumerate(ev):
        if kind != "handoff":
            continue
        m = RE_HO.search(det)
        if not m:
            continue
        no, frm, to = m.group(1), m.group(2), m.group(3)
        result, t_end, why = "실패", None, "track 없음 (다음 인계/정지 전)"
        for t2, k2, d2 in ev[i + 1:]:
            if k2 == "handoff" or (k2 == "control" and "STOP" in d2.upper()):
                break
            if d2.startswith(f"{to}: acquire -> track") or d2.startswith(f"{to}: patrol -> track"):
                result, t_end, why = "성공", t2, d2.split("(", 1)[-1].rstrip(")")
                break
            if d2.startswith(f"{to}:") and ("did not find" in d2) and k2 == "release":
                result, t_end, why = "실패", t2, d2.split(": ", 1)[-1]
                break
        rows.append({
            "no": no, "time_kst": t.strftime("%H:%M:%S.%f")[:12], "from": frm, "to": to,
            "person_xy": f"({m.group(4)}, {m.group(5)})", "result": result,
            "handoff_to_track_s": f"{(t_end - t).total_seconds():.1f}" if (t_end and result == "성공") else "",
            "detail": why,
        })

    if not rows:
        print("인계(handoff) 이벤트 없음")
        return
    print(f"{'#':>3} {'시각(KST)':12} {'방향':12} {'결과':4} {'소요(s)':>7}  내용")
    for r in rows:
        print(f"{r['no']:>3} {r['time_kst']:12} {r['from']+' -> '+r['to']:12} {r['result']:4} "
              f"{r['handoff_to_track_s']:>7}  {r['detail']}")
    ok = sum(r["result"] == "성공" for r in rows)
    print(f"\n인계 {len(rows)}건 중 성공 {ok}건 = {100 * ok / len(rows):.0f}%  (목표: 20회 중 17회 이상 = 85%)")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8-sig") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"CSV 저장: {a.csv}")


if __name__ == "__main__":
    main()
