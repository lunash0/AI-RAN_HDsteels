#!/bin/bash
# Gate 5 (retry) -- person_scanner DRY-RUN against camera_left with a human in
# the field of view. Robot must not move; every command is logged NOT PUBLISHED.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws

TOPIC="${1:-/camera_left/camera_left/color/image_rect_raw}"
DUR="${2:-80}"

echo "================================================================"
echo " GATE 5 RETRY -- DRY-RUN. The robot will NOT move."
echo " camera: $TOPIC"
echo "================================================================"
for i in 5 4 3 2 1; do
  echo "  starting in $i ...  (get into the camera's view)"
  sleep 1
done
echo "  GO  ($(date +%T))"
echo "  NOTE: YOLO model load takes ~25s; hold your position until the"
echo "        'camera is live -- beginning scan sequence' line appears."
echo

ros2 daemon stop >/dev/null 2>&1; sleep 2

timeout -s INT "$DUR" ros2 launch yolo_detector person_scanner.launch.py \
    input_topic:="$TOPIC" 2>&1 \
  | grep -vE "RTPS_TRANSPORT_SHM|^\[INFO\] \[launch\]" \
  | tee /tmp/ps_gate5b.log

echo
echo "############ detection screenshots produced ############"
ls -lt /workspace/runs/person_scanner/ 2>/dev/null | head -6
