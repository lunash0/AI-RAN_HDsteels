#!/usr/bin/env bash
# run_yolo.sh -- launch the YOLO container on the AI Worker.
#
#   ./run_yolo.sh                          -> interactive bash inside container
#   ./run_yolo.sh <launchfile> [args...]   -> ros2 launch yolo_detector <launchfile>
#   ./run_yolo.sh --build                  -> (re)build the ROS 2 workspace
#
# Examples
#   ./run_yolo.sh yolo_detector.launch.py
#   ./run_yolo.sh person_scanner.launch.py                 # DRY-RUN (default)
#   ./run_yolo.sh person_scanner.launch.py execute:=true   # MOVES THE ROBOT
#
# No proxy variables are set here on purpose: in normal operation the laptop's
# reverse tunnel is not up, and everything needed (ultralytics, yolo11n.pt,
# yolo11s.pt, fonts) is already baked into the image or stored under
# /home/robotis/yolo, so this script never needs the internet.
set -euo pipefail

# --- knobs -------------------------------------------------------------------
# Same scripts on 1091 and 1116; only the docker image differs (built per robot).
case "$(hostname)" in
  *1116) DEFAULT_IMAGE=ai-worker-yolo:1116 ;;
  *)     DEFAULT_IMAGE=ai-worker-yolo:1.0 ;;
esac
IMAGE="${IMAGE:-$DEFAULT_IMAGE}"
CONTAINER_NAME="${CONTAINER_NAME:-yolo_detector}"
RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
WORKDIR="${WORKDIR:-/home/robotis/yolo}"

# --- guards ------------------------------------------------------------------
if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  echo "ERROR: image $IMAGE not found. Build it first (needs the proxy tunnel):" >&2
  echo "  docker build --network host \\" >&2
  echo "    --build-arg http_proxy=http://127.0.0.1:8888 \\" >&2
  echo "    --build-arg https_proxy=http://127.0.0.1:8888 \\" >&2
  echo "    -t $IMAGE $WORKDIR" >&2
  exit 1
fi

if docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
  echo "ERROR: a container named '$CONTAINER_NAME' already exists." >&2
  echo "       Remove it first:  docker rm -f $CONTAINER_NAME" >&2
  exit 1
fi

# NOTE: --network host is REQUIRED on this host. The default docker bridge is
# broken here (iptables 'raw' table missing), so bridged containers fail to
# start. Host networking is also what lets us reach the robot's Zenoh router
# on 127.0.0.1:7447.
# Allocate a TTY only when we actually have one, so the script also works over
# a non-interactive `ssh WORKER '...'` or from a cron/CI context.
TTY_ARGS=()
if [ -t 0 ] && [ -t 1 ]; then TTY_ARGS=(-it); fi

DOCKER_ARGS=(
  --rm "${TTY_ARGS[@]}"
  --name "$CONTAINER_NAME"
  --runtime nvidia
  --network host
  --ipc host
  -e "RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
  -e "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
  -e HOME=/root
  -e YOLO_CONFIG_DIR=/workspace/.ultralytics
  -v "$WORKDIR:/workspace"
  -w /workspace/ros2_ws
)

# The colcon-generated console scripts must run under /opt/venv/bin/python3
# (that is where torch/ultralytics live), which is why the workspace is built
# with `/opt/venv/bin/python3 -m colcon`. See README.md.
SETUP='export HOME=/root
source /opt/ros/jazzy/setup.bash
[ -f /workspace/ros2_ws/install/setup.bash ] && source /workspace/ros2_ws/install/setup.bash'

if [[ "${1:-}" == "--build" ]]; then
  exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" bash -lc "
    $SETUP
    cd /workspace/ros2_ws
    /opt/venv/bin/python3 -m colcon build --symlink-install"
fi

if [[ $# -eq 0 ]]; then
  exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" bash -lc "$SETUP; exec bash"
fi

LAUNCH_FILE="$1"; shift
exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" bash -lc "
  $SETUP
  exec ros2 launch yolo_detector $LAUNCH_FILE $*"
