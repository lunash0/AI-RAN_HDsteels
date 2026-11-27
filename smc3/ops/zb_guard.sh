#!/usr/bin/env bash
# 2026-10-19 (선배 승인): smc3 zenoh 브리지(w1 = 1091 tcp 7447, w2 = 1116 tcp 7448)가 없으면
# 선배 zb_start.sh 로 다시 띄운다. smc3 재부팅·브리지 종료 뒤 자동 복구. cron 매분.
cd /home/wmc/bin || exit 0
# 11-09: 브리지 CPU 는 선배 WMC 와 같은 /home/wmc/bin/AI_CPUS (지금 40-49) — 파일이 없을 때만 1-3,70-71
CPUS=${AI_CPUS:-$(cat /home/wmc/bin/AI_CPUS 2>/dev/null || echo 1-3,70-71)}
for id in w1 w2; do
  pgrep -f "zenoh-bridge-ros2dds -c zb_smc3_$id.json5" >/dev/null && continue
  ./zb_start.sh zb_smc3_$id.json5 /home/wmc/logs/zb_smc3_$id.log "$CPUS" >/dev/null 2>&1
  echo "$(date "+%m-%d %H:%M:%S") restarted zb_smc3_$id" >> /home/s3/zb_guard.log
done
# 2026-10-19: 시나리오 3 서버 YOLO (:8011, yolo11l, MIG 3g) -- smc3 재부팅 뒤 안 뜨면 로봇이 느린 로봇 안 YOLO 로 대신 돈다
if ! curl -s -m3 -o /dev/null http://127.0.0.1:8011/health; then
  pgrep -f "serve_yolo_http.py.*--port 8011" >/dev/null || {
    cd /home/groot/yolo && setsid nohup bash /home/groot/yolo/serve_yolo.sh 8011 yolo11l >> /home/groot/logs/visionai_person_8011.log 2>&1 < /dev/null &
    echo "$(date "+%m-%d %H:%M:%S") restarted VisionAI :8011" >> /home/s3/zb_guard.log; }
fi
