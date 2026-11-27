#!/usr/bin/env bash
# DJ-WMC3 (2026-11-26): 로봇 1124(ffw-SNPR48A1124, ROBOTIS ai-worker 2.0.2) 전용 WMC — smc3 :8082.
#
# 선배 run_wmc_smc3.sh(w1=1091 :8080, w2=1116 :8081) 를 복사해 1124 에 맞춘 별도 스크립트.
# w1/w2 의 파일·컨테이너·포트·DDS 도메인은 건드리지 않는다.
#
#   bash /home/wmc/w3/run_zenoh_w3.sh        # 먼저: 1124 전용 zenoh 라우터 (tcp 7449)
#   bash /home/wmc/w3/run_wmc_smc3_w3.sh     # WMC 컨테이너 wmc_w3 → http://172.16.4.10:8082
#   docker logs -f wmc_w3   /   docker stop -t 30 wmc_w3
#
# w1/w2 와 다른 점 (이유: 1124 는 로봇 안 ROS 미들웨어가 Fast DDS 가 아니라 rmw_zenoh)
#   - RMW_IMPLEMENTATION=rmw_zenoh_cpp, ROS_DOMAIN_ID=30 (로봇과 같은 키 접두사).
#     w1/w2 는 Fast DDS 도메인 31/32 → 통로가 완전히 다르다.
#   - zenoh 세션은 w3 전용 라우터(127.0.0.1:7449)에만 붙는다 (zenoh_w3_session.json5).
#     smc3 의 7447/7448 은 w1/w2 의 zenoh-bridge-ros2dds 라 절대 붙으면 안 된다.
#   - 선배 앱 /home/wmc/app 은 읽기 전용(:ro)으로 마운트 — w3 가 선배 파일을 바꿀 수 없다.
#     w3 설정은 /home/wmc/w3, 데이터는 /home/wmc/data_w3.
#   - 이미지·CPU(AI_CPUS)·메모리 한도(16g)는 w1/w2 와 같다.
set -euo pipefail
NAME=wmc_w3
PORT=8082
DOMAIN=30
IMAGE=${WMC_IMAGE:-robotis/ai-worker:1.1.20}   # rmw_zenoh_cpp 0.2.9 포함 (로봇 1124 와 같은 버전)
APP=/home/wmc/app
W3=/home/wmc/w3
DATA=/home/wmc/data_w3
CPUS=${AI_CPUS:-$(cat /home/wmc/bin/AI_CPUS 2>/dev/null || echo 1-3,70-71)}

# 안전장치: w3 전용 라우터가 떠 있어야 시작 (없으면 rmw_zenoh 가 다른 포트를 찾지 않게 여기서 멈춘다)
if ! ss -ntl | grep -qE '[:.]7449 '; then
  echo "zenoh_w3 라우터(tcp 7449)가 안 떠 있다 → 먼저 bash $W3/run_zenoh_w3.sh" >&2; exit 1
fi
mkdir -p "$DATA"

docker rm -f "$NAME" >/dev/null 2>&1 || true
exec docker run -d --name "$NAME" --restart unless-stopped \
  --network=host \
  --cpuset-cpus "$CPUS" --memory 16g \
  -v "$APP":/wmc:ro \
  -v "$W3":/w3:ro \
  -v "$DATA":/wmc_data \
  -e WMC_DATA=/wmc_data \
  -e ROS_DOMAIN_ID=$DOMAIN \
  -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  -e ZENOH_SESSION_CONFIG_URI=/w3/zenoh_w3_session.json5 \
  -e ZENOH_ROUTER_CHECK_ATTEMPTS=10 \
  -e PYTHONDONTWRITEBYTECODE=1 \
  -e PYTHONPATH=/wmc/.deps \
  -e S6_KEEP_ENV=1 \
  -e HOME=/root \
  -w /wmc \
  --entrypoint bash "$IMAGE" -lc "
    source /opt/ros/jazzy/setup.bash
    source /root/ros2_ws/install/setup.bash
    exec /usr/bin/python3 -u -m wmc --config /w3/wmc.smc3.w3.yaml --port $PORT
  "
