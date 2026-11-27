#!/usr/bin/env bash
# Scenario 3 camera relay (tools/s3_cam_relay.py) as a container that survives reboots.
#   ./run_s3_cam_relay.sh          start (or restart)
#   ./run_s3_cam_relay.sh stop     stop and remove
#   ./run_s3_cam_relay.sh logs     follow its log
# It only publishes /wmc/cam/{head,wrist}/compressed while nobody else does (yields to the
# senior's onboard wmc_server), so it is harmless on 1091 where that relay already runs.
set -uo pipefail
case "$(hostname)" in
  *1116) IMAGE=ai-worker-yolo:1116 ;;
  *)     IMAGE=ai-worker-yolo:1.0 ;;
esac
NAME=s3_cam_relay
WORKDIR=/home/robotis/yolo
case "${1:-start}" in
  stop) docker rm -f $NAME >/dev/null 2>&1; echo "stopped $NAME" ;;
  logs) docker logs -f --tail 30 $NAME ;;
  start)
    docker rm -f $NAME >/dev/null 2>&1 || true
    docker run -d --name $NAME --restart unless-stopped --network host --ipc host \
      -v "$WORKDIR:/workspace" -w /workspace --entrypoint bash "$IMAGE" -lc "
        export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
        source /opt/ros/jazzy/setup.bash
        exec /opt/venv/bin/python -u /workspace/tools/s3_cam_relay.py" >/dev/null && echo "started $NAME ($IMAGE)" ;;
  *) echo "usage: $0 [start|stop|logs]" >&2; exit 2 ;;
esac
