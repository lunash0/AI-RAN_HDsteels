#!/bin/bash
# Gate 5 -- person_scanner DRY-RUN against the REAL camera. Robot must not move.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws

TOPIC="${1:-/camera_left/camera_left/color/image_rect_raw}"
DUR="${2:-55}"
echo "input_topic = $TOPIC   (DRY-RUN, nothing will be published)"
ros2 daemon stop >/dev/null 2>&1; sleep 2

timeout -s INT "$DUR" ros2 launch yolo_detector person_scanner.launch.py \
    input_topic:="$TOPIC" 2>&1 \
  | grep -vE "RTPS_TRANSPORT_SHM|^\[INFO\] \[launch\]" \
  | tee /tmp/ps_gate5.log

echo
echo "############ what the camera actually sees ############"
python3 /workspace/capture_frame.py "$TOPIC" /workspace/runs/gate5_view.jpg
