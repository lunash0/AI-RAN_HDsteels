#!/bin/bash
# GATE 6 -- REAL MOTION. /cmd_vel WILL be published. The base WILL rotate.
#
# base_scanner no longer has an absolute timeout, so the `timeout` below is the
# ONLY time bound on this run. Everything else (person hold, camera watchdog,
# odom watchdog) is condition-based, not time-based.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws

TOPIC="${1:-/zed/zed_node/left/image_rect_color}"
RUN_SECONDS="${2:-120}"

ros2 daemon stop >/dev/null 2>&1; sleep 2

echo "=== preflight (script side) ==="
HW=$(timeout 30 ros2 control list_hardware_components 2>/dev/null)
CT=$(timeout 30 ros2 control list_controllers 2>/dev/null)
fail=0
# `state:` is several lines below `name:`, and the gap is not fixed -- walk to
# the next state line instead of assuming an offset.
state_of() {
  echo "$HW" | awk -v want="name: $1" '
    index($0, want) { found = 1; next }
    found && /state:/ { print; exit }'
}
for c in ffw_sg2_base ffw_sg2_follower; do
  st="$(state_of "$c")"
  if echo "$st" | grep -q "label=active"; then
    echo "  $c: active"
  else
    echo "  $c: NOT ACTIVE  [${st:-missing}]"; fail=1
  fi
done
if echo "$CT" | grep -q "swerve_drive_controller.*active"; then
  echo "  swerve_drive_controller: active"
else
  echo "  swerve_drive_controller: NOT ACTIVE"; fail=1
fi
if [ "$fail" -ne 0 ]; then
  echo "ABORT: prerequisites not met, not moving the robot." >&2
  exit 1
fi

echo
echo "################################################################"
echo " GATE 6 -- EXECUTE.  THE BASE WILL PHYSICALLY ROTATE."
echo "   <=0.15 rad/s, in-place only, +-80 deg turnaround"
echo "   NO absolute timeout in the node -- this run is bounded"
echo "   externally at ${RUN_SECONDS}s by the harness."
echo "   stops on 3 person frames, resumes 2.0s after they leave"
echo "################################################################"
echo "지금 실행합니다 / EXECUTING NOW"
for i in 3 2 1; do echo "  $i ..."; sleep 1; done

timeout -s INT "$RUN_SECONDS" ros2 launch yolo_detector base_scanner.launch.py \
    execute:=true input_topic:="$TOPIC" 2>&1 \
  | grep -vE "RTPS_TRANSPORT_SHM|^\[INFO\] \[launch\]|QFontDatabase|Note that Qt|xcb_shm"
echo "################ run finished ################"
