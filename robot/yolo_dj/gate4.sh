#!/bin/bash
# Gate 4 -- measure yolo_node FPS against the REAL camera.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws

TOPIC="${1:-/camera_left/camera_left/color/image_rect_raw}"
echo "input_topic = $TOPIC"
ros2 daemon stop >/dev/null 2>&1; sleep 2

ros2 launch yolo_detector yolo_detector.launch.py input_topic:="$TOPIC" >/tmp/yn.log 2>&1 &
sleep 50

echo "===== ros2 topic hz /yolo/detections ====="
timeout 20 ros2 topic hz /yolo/detections 2>&1 | grep -vE "RTPS_TRANSPORT_SHM" | head -6
echo "===== ros2 topic hz $TOPIC (camera itself, for comparison) ====="
timeout 15 ros2 topic hz "$TOPIC" 2>&1 | grep -E "average rate" | head -2
echo "===== yolo_node self-reported FPS ====="
grep -E "FPS" /tmp/yn.log | tail -5
echo "===== errors ====="
grep -iE "error|traceback|exception" /tmp/yn.log | head -8
echo "===== detections sample ====="
timeout 20 ros2 topic echo /yolo/detections --once 2>&1 | grep -vE "RTPS_TRANSPORT_SHM" | head -18
