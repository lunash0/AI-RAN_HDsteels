#!/usr/bin/env bash
# run_scan.sh -- the one command an operator needs.
#
# DJ 2026-11-27 당진 (~/yolo_dj): 판교 ~/yolo/run_scan.sh 복사본. 판교와 다른 점:
#   로봇별 이미지·미들웨어 (1124 = ai-worker-yolo:1124 + rmw_zenoh, 1116 = ai-worker-yolo:1116 + Fast DDS),
#   컨테이너 이름 yolo_dj_detector (1116 의 판교 yolo_detector 와 안 겹치게), 폴더 /home/robotis/yolo_dj,
#   --s3 판정 서버 = smc3 :8191 (당진 s3dj_coord. 판교 판정 서버는 그대로).
#
#   ./run_scan.sh                     dry-run. Robot does NOT move. Start here.
#   ./run_scan.sh --execute           REAL MOTION. Hand on the e-stop.
#   ./run_scan.sh --execute --record  ... and save the annotated mp4
#   ./run_scan.sh --check             only check whether the robot is ready
#   ./run_scan.sh --recover           re-activate the dynamixel buses/controller
#
# Phase 2 (2026-09-30) -- FOLLOWING:
#   ./run_scan.sh --follow                      dry-run: logs the drive it WOULD send
#   ./run_scan.sh --follow --execute            the robot DRIVES toward the LEFTMOST person (<= 0.20 m/s, to 7 m),
#                                               holds --dist (default 1.5 m from base_link)
#                                               and FULL-STOPS when the lidar sees anything
#                                               < 0.6 m from the body (person or obstacle)
#   ./run_scan.sh --follow --dist 2.0 --execute
#
# Phase 3 (2026-10-01) -- YOLO ON THE smc3 SERVER (5G):
#   ./run_scan.sh --follow --detector auto              dry-run, server YOLO with automatic fallback to local
#   ./run_scan.sh --follow --detector auto --execute    live
#   ./run_scan.sh --follow --detector remote --server http://172.16.4.10:8011 --execute
#
# Options
#   --kp N        tracking gain (default 0.6; use 0.15 when checking the sign)
#   --dist N      following distance from base_link [m] (1.3 .. 3.0), with --follow
#   --detector M  local (default) | remote | auto   -- where YOLO runs
#   --server URL  YOLO shim base URL (default http://172.16.4.10:8011)
#   --dist-method M  cluster (default: lidar object under the bbox) | window (old +-5 deg)
#   --s3          scenario 3 (two robots, areas, handover): = --follow --detector auto --coord http://172.16.4.10:8191 (DJ)
#                 drives ONLY while the smc3 coordinator says track (dry-run unless --execute)
#   --coord URL   scenario 3 coordinator URL
#   --topic T     camera topic (default the head ZED)
#   --no-gui      do not start the viewer
#
# Stopping: Ctrl-C. There is no time limit -- the run ends only on the person
# hold, a watchdog, or Ctrl-C.
set -uo pipefail

# Same scripts on every robot; the docker image and the ROS middleware differ (built per robot).
case "$(hostname)" in
  *1124) DEFAULT_IMAGE=ai-worker-yolo:1124; DEFAULT_RMW=rmw_zenoh_cpp; PY_EXTRA=/opt/venv/lib/python3.12/site-packages ;;     # DJ: ROBOTIS 2.0.2 = rmw_zenoh
  *1116) DEFAULT_IMAGE=ai-worker-yolo:1116; DEFAULT_RMW=rmw_fastrtps_cpp ;;
  *)     DEFAULT_IMAGE=ai-worker-yolo:1.0;  DEFAULT_RMW=rmw_fastrtps_cpp ;;
esac
IMAGE="${IMAGE:-$DEFAULT_IMAGE}"
NAME="${NAME:-yolo_dj_detector}"
WORKDIR="${WORKDIR:-/home/robotis/yolo_dj}"
TOPIC="/zed/zed_node/left/image_rect_color"
RMW="${RMW:-$DEFAULT_RMW}"
# DJ: 1124 는 colcon 이 만든 실행 파일이 /usr/bin/python3 로 도는데 torch·ultralytics 는 /opt/venv 에만 있다
#     -> 1124 만 venv site-packages 를 PYTHONPATH 뒤에 붙인다 (1091·1116 이미지는 원래대로)
PY_EXTRA="${PY_EXTRA:-}"
DOMAIN=30
NOVNC_PORT="${NOVNC_PORT:-8090}"
VIEW_URL="http://$(hostname -I 2>/dev/null | awk '{print $1}'):${NOVNC_PORT}"
[[ "$VIEW_URL" == "http://:${NOVNC_PORT}" ]] && VIEW_URL="http://192.168.6.2:${NOVNC_PORT}"

STOP=0; EXECUTE=0; RECORD=0; GUI=true; CHECK_ONLY=0; RECOVER=0; KP=""; FOLLOW=0; DIST=""; DETECTOR="local"; SERVER="http://172.16.4.10:8011"; DIST_METHOD="cluster"; COORD=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --execute) EXECUTE=1 ;;
    --record)  RECORD=1 ;;
    --no-gui)  GUI=false ;;
    --check)   CHECK_ONLY=1 ;;
    --stop)    STOP=1 ;;   # 11-08: stop the scenario-3 auto-restart loop and the container
    --recover) RECOVER=1 ;;
    --kp)      KP="$2"; shift ;;
    --follow)  FOLLOW=1 ;;
    --dist)    DIST="$2"; shift ;;
    --detector) DETECTOR="$2"; shift ;;
    --server)  SERVER="$2"; shift ;;
    --dist-method) DIST_METHOD="$2"; shift ;;
    --s3)      FOLLOW=1; DETECTOR="auto"; COORD="${COORD:-http://172.16.4.10:8191}"; DIST="${DIST:-1.1}" ;;  # 11-08: follow to 1.1 m
    --coord)   COORD="$2"; FOLLOW=1; shift ;;
    --topic)   TOPIC="$2"; shift ;;
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done

# 11-08 scenario 3: base_scanner is restarted 4 s after it exits (odom/scan fault, crash, docker rm).
# Stop for real with:  ./run_scan.sh --stop
S3_STOPFILE="$WORKDIR/.s3_stop"; S3_PIDFILE="$WORKDIR/.s3_supervisor.pid"
if [[ $STOP -eq 1 ]]; then
  touch "$S3_STOPFILE"
  if [[ -f "$S3_PIDFILE" ]]; then kill "$(cat "$S3_PIDFILE")" 2>/dev/null; rm -f "$S3_PIDFILE"; fi
  docker rm -f "$NAME" >/dev/null 2>&1
  echo "scenario-3 base_scanner stopped (auto-restart off)"; exit 0
fi

ros() {  # run a ros2 command inside a throwaway container
  timeout 120 docker run --rm --network host --ipc host "$IMAGE" bash -lc "
    export HOME=/root RMW_IMPLEMENTATION=$RMW ROS_DOMAIN_ID=$DOMAIN
    source /opt/ros/jazzy/setup.bash
    ros2 daemon stop >/dev/null 2>&1; sleep 1
    $1" 2>/dev/null
}

hw_state() { echo "$1" | awk -v w="name: $2" 'index($0,w){f=1;next} f&&/state:/{print;exit}'; }

echo "── checking the robot ─────────────────────────────────────"
SNAP="$(ros 'ros2 control list_hardware_components 2>/dev/null;
             echo "@@CTRL@@";
             ros2 control list_controllers 2>/dev/null;
             echo "@@TOPICS@@";
             ros2 topic list 2>/dev/null')"
HW="${SNAP%%@@CTRL@@*}"
REST="${SNAP#*@@CTRL@@}"
CTRL="${REST%%@@TOPICS@@*}"
TOPICS="${REST#*@@TOPICS@@}"

ready=1
for c in ffw_sg2_base ffw_sg2_follower; do
  if echo "$(hw_state "$HW" "$c")" | grep -q "label=active"; then
    echo "  [ok]   $c"
  else
    echo "  [FAIL] $c  is not active"; ready=0
  fi
done
if echo "$CTRL" | grep -q "swerve_drive_controller.*active"; then
  echo "  [ok]   swerve_drive_controller"
else
  echo "  [FAIL] swerve_drive_controller is not active"; ready=0
fi
if echo "$TOPICS" | grep -qx "/odom"; then echo "  [ok]   /odom";
else echo "  [FAIL] /odom missing"; ready=0; fi
if echo "$TOPICS" | grep -qx "$TOPIC"; then echo "  [ok]   $TOPIC";
else echo "  [FAIL] camera topic $TOPIC missing"; ready=0; fi
if echo "$TOPICS" | grep -qx "/zed/zed_node/left/camera_info"; then echo "  [ok]   /zed/zed_node/left/camera_info  (intrinsics read live)";
else echo "  [warn] /zed/zed_node/left/camera_info missing -- bearing uses the 672-px fallback intrinsics"; fi
if [[ "$DETECTOR" != "local" ]]; then
  # Server YOLO: the shim must answer /health over the 5G path (robot -> smc3).
  H="$(curl -s -m 4 "$SERVER/health" 2>/dev/null)"
  if echo "$H" | grep -q '"status": *"ok"'; then
    echo "  [ok]   VisionAI server $SERVER  ($(echo "$H" | grep -o '"model": *"[^"]*"' | head -1), $(echo "$H" | grep -o '"device": *"[^"]*"' | cut -c1-40))"
  elif [[ "$DETECTOR" == "auto" ]]; then
    echo "  [warn] VisionAI server $SERVER not answering -- auto mode will run LOCAL VisionAI until it does"
  else
    echo "  [FAIL] VisionAI server $SERVER not answering (detector=remote has no fallback)"; ready=0
  fi
  if echo "$TOPICS" | grep -qx "/zed/zed_node/left/image_rect_color/compressed"; then echo "  [ok]   compressed camera topic (sent to the server)";
  else echo "  [FAIL] /zed/zed_node/left/image_rect_color/compressed missing"; ready=0; fi
fi
if [[ -n "$COORD" ]]; then
  if curl -s -m 4 "$COORD/s3/health" 2>/dev/null | grep -q '"ok"'; then echo "  [ok]   scenario 3 coordinator $COORD";
  else echo "  [FAIL] scenario 3 coordinator $COORD not answering (bash /home/s3dj/run_s3dj.sh up on smc3)"; ready=0; fi
fi
if [[ $FOLLOW -eq 1 ]]; then
  # Following needs the merged lidar: it is BOTH the distance source and the
  # proximity stop. Check that it actually publishes, not just that the name exists.
  if echo "$TOPICS" | grep -qx "/scan"; then
    SCAN_HZ="$(ros 'timeout 6 ros2 topic hz /scan 2>&1 | grep -m1 average' | awk '{print $3}')"
    if [[ -n "$SCAN_HZ" ]]; then echo "  [ok]   /scan  (${SCAN_HZ} Hz)";
    else echo "  [FAIL] /scan exists but publishes nothing (dual_laser_merger / lidars down?)"; ready=0; fi
  else echo "  [FAIL] /scan missing -- following refused"; ready=0; fi
fi
NOVNC_OK=0
if [[ "$GUI" == "true" ]]; then
  if docker ps --format '{{.Names}}' | grep -qx 'novnc-server'; then
    echo "  [ok]   novnc-server  ->  $VIEW_URL"; NOVNC_OK=1
  else
    # Not fatal: live_view falls back to printing in the terminal.
    echo "  [warn] novnc-server is not running -- the viewer will print to"
    echo "         this terminal instead of drawing a window"
  fi
fi

if [[ $RECOVER -eq 1 ]]; then
  echo
  echo "── recovering ─────────────────────────────────────────────"
  ros "ros2 control set_hardware_component_state ffw_sg2_follower active;
       ros2 control set_hardware_component_state ffw_sg2_base active;
       ros2 control set_controller_state swerve_drive_controller active" \
    | grep -Ei 'success|error' || true
  echo "  re-run without --recover to verify."
  exit 0
fi

if [[ $ready -ne 1 ]]; then
  cat <<'EOF'

  ROBOT NOT READY -- not starting.

  Most common cause: a dynamixel bus dropped and controller_manager
  deactivated the component. Try:

      ./run_scan.sh --recover && ./run_scan.sh --check

  If the camera topic is missing, the ZED is not running:

      docker exec -d ai_worker bash -lc \
        'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && \
         ROS_DOMAIN_ID=30 ros2 launch ffw_bringup camera_zed.launch.py camera_model:=zedm'

  If recovery keeps failing, it is physical: check the dynamixel
  connectors and power. Do not keep retrying in software.
EOF
  exit 1
fi
echo "  robot is ready."
[[ $CHECK_ONLY -eq 1 ]] && exit 0

docker rm -f "$NAME" >/dev/null 2>&1

ARGS=("input_topic:=$TOPIC" "gui:=$GUI")
[[ $EXECUTE -eq 1 ]] && ARGS+=("execute:=true")
[[ $RECORD  -eq 1 ]] && ARGS+=("record:=true")
[[ -n "$KP" ]] && ARGS+=("track_kp:=$KP")
[[ $FOLLOW -eq 1 ]] && ARGS+=("follow:=true")
[[ -n "$DIST" ]] && ARGS+=("target_dist:=$DIST")
ARGS+=("detector:=$DETECTOR" "server:=$SERVER" "dist_method:=$DIST_METHOD")
[[ -n "$COORD" ]] && ARGS+=("coord:=$COORD")
[[ "$DETECTOR" != "local" ]] && ARGS+=("viewer:=overlay")   # 10-19: server YOLO -> viewer draws base_scanner boxes (no 2nd YOLO)

echo
if [[ $EXECUTE -eq 1 ]]; then
  cat <<EOF
──────────────────────────────────────────────────────────────
  EXECUTE -- THE ROBOT WILL PHYSICALLY ROTATE.
  Keep a hand on the e-stop. Ctrl-C stops it; there is no timer.
    <=0.15 rad/s scanning, <=0.12 rad/s tracking, in-place only
    stops on 3 person frames, tracks them, resumes when they leave
──────────────────────────────────────────────────────────────
EOF
  if [[ $FOLLOW -eq 1 ]]; then
    cat <<EOF2
  FOLLOW -- THE ROBOT WILL ALSO DRIVE FORWARD (<= 0.20 m/s), out to 7 m.
    target: LEFTMOST person in the image. holds ${DIST:-1.5} m from base_link
    FULL STOP when the lidar sees ANYTHING < 0.6 m from the body, ahead (+-90 deg)
    resumes when clear >= 0.75 m for 1 s. Lidar lost 1 s -> run ends.
──────────────────────────────────────────────────────────────
EOF2
  fi
  for i in 3 2 1; do echo "  starting in $i ..."; sleep 1; done
else
  echo "  DRY-RUN -- the robot will not move (every command logs NOT PUBLISHED)."
  [[ $FOLLOW -eq 1 ]] && echo "  FOLLOW (dry-run) -- watch 'FOLLOW dist=... vx=...' and 'PROX' lines in the log."
  [[ "$DETECTOR" != "local" ]] && echo "  DETECTOR $DETECTOR -- watch 'REMOTE ... FPS rtt=' lines; 'FALLING BACK TO LOCAL' means the server path failed."
fi
[[ $RECORD -eq 1 ]] && echo "  recording -> $WORKDIR/runs/videos/"
if [[ "$GUI" == "true" && $NOVNC_OK -eq 1 ]]; then
  cat <<EOF

  ┌──────────────────────────────────────────────────────────┐
  │  WATCH IT HERE:   $VIEW_URL
  │  (open in a browser -- the viewer window is already up)   │
  └──────────────────────────────────────────────────────────┘
EOF
fi
echo

# TTY only when we have one, so this also works over `ssh WORKER '...'`.
TTY_ARGS=()
if [ -t 0 ] && [ -t 1 ]; then TTY_ARGS=(-it); fi

run_container() {
  docker run "${TTY_ARGS[@]}" --runtime nvidia --network host --ipc host \
    --name "$NAME" -v "$WORKDIR:/workspace" -w /workspace/ros2_ws "$IMAGE" bash -lc "
      export HOME=/root RMW_IMPLEMENTATION=$RMW ROS_DOMAIN_ID=$DOMAIN
      export YOLO_CONFIG_DIR=/workspace/.ultralytics
      source /opt/ros/jazzy/setup.bash
      source install/setup.bash
      [ -n \"$PY_EXTRA\" ] && export PYTHONPATH=\"\$PYTHONPATH:$PY_EXTRA\"
      exec ros2 launch yolo_detector base_scanner.launch.py ${ARGS[*]}"
}

if [[ -z "$COORD" ]]; then
  run_container; exit $?                      # single-robot runs: unchanged (no restart)
fi

# scenario 3 supervisor (11-08): restart 4 s after any exit until ./run_scan.sh --stop or Ctrl-C
if [[ -f "$S3_PIDFILE" ]] && kill -0 "$(cat "$S3_PIDFILE")" 2>/dev/null && [[ "$(cat "$S3_PIDFILE")" != "$$" ]]; then
  kill "$(cat "$S3_PIDFILE")" 2>/dev/null     # only one supervisor at a time
fi
rm -f "$S3_STOPFILE"; echo $$ > "$S3_PIDFILE"
trap 'touch "$S3_STOPFILE"; docker rm -f "$NAME" >/dev/null 2>&1; rm -f "$S3_PIDFILE"; exit 0' INT TERM
n=0
while :; do
  docker rm -f "$NAME" >/dev/null 2>&1
  run_container; rc=$?
  [[ -f "$S3_STOPFILE" ]] && break
  n=$((n+1))
  echo "[$(date +%H:%M:%S)] S3 SUPERVISOR: base_scanner exited (rc=$rc) -- restart #$n in 4 s (stop: ./run_scan.sh --stop)"
  sleep 4
  [[ -f "$S3_STOPFILE" ]] && break
done
rm -f "$S3_PIDFILE"
echo "scenario-3 supervisor stopped"
