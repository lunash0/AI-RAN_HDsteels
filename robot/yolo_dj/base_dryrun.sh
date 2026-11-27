#!/bin/bash
# base_scanner DRY-RUN. No Twist is published; the robot must not move.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws
TOPIC="${1:-/zed/zed_node/left/image_rect_color}"
DUR="${2:-75}"
echo "================================================================"
echo " base_scanner DRY-RUN -- the robot will NOT move."
echo " camera: $TOPIC"
echo "================================================================"
ros2 daemon stop >/dev/null 2>&1; sleep 2
timeout -s INT "$DUR" ros2 launch yolo_detector base_scanner.launch.py \
    input_topic:="$TOPIC" 2>&1 \
  | grep -vE "RTPS_TRANSPORT_SHM|^\[INFO\] \[launch\]"
