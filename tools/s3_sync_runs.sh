#!/usr/bin/env bash
# 시나리오 3 회차 기록 자동 복사 (2026-11-15)
#   smc3 /home/s3/runs/<날짜>/run_NN_HHMMSS/  ──(scp 읽기만)──▶  노트북 AI-RAN\시나리오3_회차기록\<날짜>\run_NN_HHMMSS\
# - 판정 서버가 [정지] 때 저장을 끝낸 회차(run.json status=done)만, 노트북에 아직 없는 것만 받는다. smc3 에는 아무것도 쓰지 않는다.
# - 새로 받은 회차는 README.md 표에 한 줄 추가 ('무엇이었나' 칸은 사람이 채움).
# - 자동 실행 없음 (11-15 사용자: "저장될 때만 그때그때 복사"). 회차가 저장되면 Claude 가 이걸 한 번 돌린다. 유선(172.16.4.x) 이 아니면 조용히 끝난다.
# 실행:  bash ~/s3_sync/sync_runs.sh      기록: ~/s3_sync/sync.log
set -u
DEST="${S3_RUNS_DEST:-/c/Users/camor/Desktop/06_업무/과제개발/AI-RAN/시나리오3_회차기록}"   # 시험할 땐 S3_RUNS_DEST=<다른 폴더>
HERE="$(cd "$(dirname "$0")" && pwd)"
LOG="$HERE/sync.log"; LOCK="$HERE/.lock"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=5)
log(){ echo "$(date '+%m-%d %H:%M:%S') $*" >> "$LOG"; }

# 겹쳐 실행 방지 (앞 실행이 10분 넘게 걸린 잠금은 버림)
if [ -d "$LOCK" ] && [ -z "$(find "$LOCK" -maxdepth 0 -mmin +10 2>/dev/null)" ]; then exit 0; fi
rm -rf "$LOCK"; mkdir "$LOCK" || exit 0
trap 'rm -rf "$LOCK"' EXIT

# smc3 의 끝난 회차 목록: 날짜/폴더|시작 KST|길이 s|인계 시도|성공
LIST=$("${SSH[@]}" SMC3 'cd /home/s3/runs 2>/dev/null && python3 - <<EOF
import glob, json
for p in sorted(glob.glob("2*/run_*/run.json")):
    try:
        r = json.load(open(p))
    except Exception:
        continue
    if r.get("status") not in ("done", "partial"):   # recording = 아직 진행 중
        continue
    h = r.get("handoffs") or {}
    print("|".join([p[:-len("/run.json")], (r.get("start") or {}).get("kst") or "", str(r.get("duration_s") or ""),
                    str(h.get("attempts", "")), str(h.get("ok", "")), r.get("status")]))
EOF' 2>/dev/null) || exit 0     # smc3 연결 안 됨 → 다음 회차에 다시

NEW=0
while IFS='|' read -r rel kst dur att ok st; do
  [ -n "$rel" ] || continue
  [ -f "$DEST/$rel/run.json" ] && continue                      # 이미 있음
  day=${rel%%/*}; tmp="$DEST/$day/.part_${rel##*/}"
  mkdir -p "$DEST/$day"; rm -rf "$tmp"
  if scp -q -o BatchMode=yes -o ConnectTimeout=5 -r "SMC3:/home/s3/runs/$rel" "$tmp" 2>>"$LOG"; then
    mv "$tmp" "$DEST/$rel"
    n=$(ls "$DEST/$rel" | wc -l)
    # README 표 끝(다음 '## ' 제목 앞 빈 줄 바로 위)에 한 줄 추가
    note="(자동 복사 — 무엇이었나 적기)"; [ "$st" = partial ] && note="(자동 복사 — 일부 파일 저장 실패 = partial, 무엇이었나 적기)"
    row="| $rel | ${kst:5:11} | $(printf '%.0f' "${dur:-0}") s | ${att} / ${ok} | $note |"
    python -I -X utf8 - "$DEST/README.md" "$row" "$rel" <<'PY'
import sys
p, row, rel = sys.argv[1], sys.argv[2], sys.argv[3]
lines = open(p, encoding="utf-8").read().split("\n")
if any(l.startswith(f"| {rel} |") for l in lines):     # 이미 적힌 회차
    sys.exit(0)
last = max(i for i, l in enumerate(lines) if l.startswith("| 2026") or l.startswith("| 2027"))
lines.insert(last + 1, row)
open(p, "w", encoding="utf-8", newline="\n").write("\n".join(lines))
PY
    log "복사: $rel ($n 파일, 인계 $att/$ok)"; NEW=$((NEW+1))
  else
    rm -rf "$tmp"; log "실패: $rel (다음 회차에 다시)"
  fi
done <<< "$LIST"
[ $NEW -gt 0 ] && log "새 회차 $NEW 개"
exit 0
