#!/usr/bin/env bash
# DJ-WMC3 (2026-11-26): 로봇 1124 → smc3 WMC(:8082) 연결용 중계 zenoh 라우터 컨테이너 zenoh_relay_1124.
#   로봇 기존 zenoh_daemon(7447, ROBOTIS) 에 붙어서, 5G 로 smc3 의 1124 전용 라우터(172.16.4.10:7449)에 이어 준다.
#   ROBOTIS 컨테이너(ai_worker·zenoh_daemon·cyclo_*)와 그 설정은 건드리지 않는다.
#   smc3 로 나가는 무거운 토픽은 zenoh_relay_1124.json5 의 downsampling 으로 주기 제한.
#
#   bash /mnt/ssd/dj_wmc3/run_zenoh_relay_1124.sh   시작 (재부팅 뒤에도 자동: --restart unless-stopped)
#   docker logs -f zenoh_relay_1124                  로그
#   docker rm -f zenoh_relay_1124                    끄기 = smc3 WMC(:8082) 와의 연결만 끊긴다 (로봇 자체 동작 영향 없음)
set -euo pipefail
NAME=zenoh_relay_1124
DIR=$(cd "$(dirname "$0")" && pwd)
IMAGE=${RELAY_IMAGE:-robotis/zenoh-daemon:latest}   # 기존 zenoh_daemon 과 같은 이미지 (rmw_zenoh 0.2.9)

docker rm -f "$NAME" >/dev/null 2>&1 || true
exec docker run -d --name "$NAME" --restart unless-stopped \
  --network=host \
  --memory 512m \
  -v "$DIR":/cfg:ro \
  -e ZENOH_ROUTER_CONFIG_URI=/cfg/zenoh_relay_1124.json5 \
  --entrypoint bash "$IMAGE" -c "
    source /opt/ros/jazzy/setup.bash
    exec ros2 run rmw_zenoh_cpp rmw_zenohd
  "
