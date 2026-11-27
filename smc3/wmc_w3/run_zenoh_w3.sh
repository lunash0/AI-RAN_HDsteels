#!/usr/bin/env bash
# DJ-WMC3 (2026-11-26): smc3 의 로봇 1124 전용 zenoh 라우터 컨테이너 zenoh_w3 (tcp 7449).
#   - 로봇 1124 의 중계 라우터(zenoh_relay_1124)가 5G 로 여기에 붙고, wmc_w3 노드들이 127.0.0.1:7449 로 붙는다.
#   - w1/w2 의 zenoh-bridge-ros2dds 라우터(7447/7448, /home/wmc/bin)와 별개 — 그쪽 파일·프로세스는 건드리지 않는다.
#   bash /home/wmc/w3/run_zenoh_w3.sh   /   docker logs -f zenoh_w3   /   docker stop -t 10 zenoh_w3
set -euo pipefail
NAME=zenoh_w3
IMAGE=${WMC_IMAGE:-robotis/ai-worker:1.1.20}   # rmw_zenoh_cpp 0.2.9 (로봇 1124 와 같은 버전)
W3=/home/wmc/w3
CPUS=${AI_CPUS:-$(cat /home/wmc/bin/AI_CPUS 2>/dev/null || echo 1-3,70-71)}

if ss -ntl | grep -qE '[:.]7449 ' && ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
  echo "tcp 7449 를 다른 프로세스가 쓰고 있다 — 중단" >&2; exit 1
fi
docker rm -f "$NAME" >/dev/null 2>&1 || true
exec docker run -d --name "$NAME" --restart unless-stopped \
  --network=host \
  --cpuset-cpus "$CPUS" --memory 1g \
  -v "$W3":/w3:ro \
  -e ZENOH_ROUTER_CONFIG_URI=/w3/zenoh_w3_router.json5 \
  -e HOME=/root \
  --entrypoint bash "$IMAGE" -lc "
    source /opt/ros/jazzy/setup.bash
    exec ros2 run rmw_zenoh_cpp rmw_zenohd
  "
