#!/usr/bin/env bash
# run_view.sh -- (re)start the read-only live viewer.
#
#   ./run_view.sh                       -> GUI on the existing noVNC display :99
#   ./run_view.sh --no-gui              -> live status line in this terminal
#   ./run_view.sh --input-topic /cam/x  -> any live_view.py flag is passed through
#
# The viewer only SUBSCRIBES. It never publishes and cannot move the robot, so
# it is safe to run alongside base_scanner / person_scanner.
#
# No proxy variables: everything it needs (ultralytics, yolo11n.pt, fonts) is
# already in the image or under /home/robotis/yolo, so this never needs the
# internet.
set -euo pipefail

# DJ 2026-11-27 당진 (~/yolo_dj): 로봇별 이미지·미들웨어, 컨테이너 이름 yolo_dj_view (판교 yolo_view 와 안 겹치게).
case "$(hostname)" in
  *1124) DEFAULT_IMAGE=ai-worker-yolo:1124; DEFAULT_RMW=rmw_zenoh_cpp ;;
  *1116) DEFAULT_IMAGE=ai-worker-yolo:1116; DEFAULT_RMW=rmw_fastrtps_cpp ;;
  *)     DEFAULT_IMAGE=ai-worker-yolo:1.0;  DEFAULT_RMW=rmw_fastrtps_cpp ;;
esac
IMAGE="${IMAGE:-$DEFAULT_IMAGE}"
CONTAINER_NAME="${CONTAINER_NAME:-yolo_dj_view}"
RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-$DEFAULT_RMW}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
WORKDIR="${WORKDIR:-/home/robotis/yolo_dj}"
# Xvfb inside the novnc-server container listens on TCP :99; noVNC serves it on 8090.
VIEW_DISPLAY="${VIEW_DISPLAY:-localhost:99}"
NOVNC_PORT="${NOVNC_PORT:-8090}"

# --- parse args: pull out --no-gui, pass everything else to live_view.py ------
GUI=1
ARGS=()
for a in "$@"; do
  if [[ "$a" == "--no-gui" ]]; then GUI=0; else ARGS+=("$a"); fi
done

# --- guards ------------------------------------------------------------------
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "ERROR: image $IMAGE not found. Build it first (see README.md)." >&2
  exit 1
fi

if [[ $GUI -eq 1 ]]; then
  if ! docker ps --format '{{.Names}}' | grep -qx 'novnc-server'; then
    echo "ERROR: container 'novnc-server' is not running, so there is no X" >&2
    echo "       display :99 to draw on. Use --no-gui for terminal mode." >&2
    exit 1
  fi
fi

# Always replace: this script exists to (re)start the viewer.
if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
  echo "removing existing container '$CONTAINER_NAME' ..."
  docker rm -f "$CONTAINER_NAME" >/dev/null
fi

# --network host is mandatory on this host: the default docker bridge is broken
# (iptables 'raw' table missing) and host networking is also how we reach both
# the ROS graph on domain 30 and the Xvfb TCP port.
COMMON=(
  --name "$CONTAINER_NAME"
  --runtime nvidia
  --network host
  --ipc host
  -v "$WORKDIR:/workspace"
  -w /workspace/ros2_ws
)

# s6-overlay swallows container env, so export inside the shell as well.
# HOME must be set or rcl logging init fails and ros2 prints nothing.
INNER="export HOME=/root
export RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION
export ROS_DOMAIN_ID=$ROS_DOMAIN_ID
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash"

if [[ $GUI -eq 0 ]]; then
  TTY_ARGS=()
  if [ -t 0 ] && [ -t 1 ]; then TTY_ARGS=(-it); fi
  echo "starting viewer in TERMINAL mode (Ctrl-C to stop) ..."
  exec docker run --rm "${TTY_ARGS[@]}" "${COMMON[@]}" "$IMAGE" bash -lc \
    "$INNER
     exec python3 /workspace/live_view.py --no-gui ${ARGS[*]:-}"
fi

echo "starting viewer in GUI mode on DISPLAY=$VIEW_DISPLAY ..."
docker run -d "${COMMON[@]}" -e "DISPLAY=$VIEW_DISPLAY" "$IMAGE" bash -lc \
  "$INNER
   export DISPLAY=$VIEW_DISPLAY
   exec python3 /workspace/live_view.py ${ARGS[*]:-}" >/dev/null

# The YOLO model takes ~20 s to load before the first frame is drawn.
printf 'loading YOLO model'
for _ in $(seq 1 24); do
  if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    echo
    echo "ERROR: viewer container exited early. Logs:" >&2
    docker logs "$CONTAINER_NAME" 2>&1 | tail -20 >&2
    exit 1
  fi
  printf '.'
  sleep 1
done
echo ' ready'

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
IP="${IP:-192.168.6.2}"
cat <<EOF

  ────────────────────────────────────────────────────────────
   viewer running as container '$CONTAINER_NAME'

     open in a browser:   http://$IP:$NOVNC_PORT

   the window shows the ZED image with person boxes, the
   heading gauge (-90 .. +90 with the +-80 turnaround marks),
   the detection streak and the current FPS.

     stop:   docker rm -f $CONTAINER_NAME
     logs:   docker logs -f $CONTAINER_NAME
  ────────────────────────────────────────────────────────────

EOF
