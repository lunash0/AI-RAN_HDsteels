#!/bin/bash
# Deterministic resume test. Synthetic camera: person appears at t=8s and is
# removed at t=20s, so the scanner must confirm, hold, then resume by itself.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws
ros2 daemon stop >/dev/null 2>&1; sleep 2
ros2 run yolo_detector fake_camera --topic /sim/img \
    --person-after 38 --person-until 52 --rate 15 >/tmp/fc.log 2>&1 &
timeout -s INT 95 ros2 launch yolo_detector base_scanner.launch.py \
    input_topic:=/sim/img gui:=false 2>&1 \
  | grep -vE "RTPS_TRANSPORT_SHM|^\[INFO\] \[launch\]"
echo "===== fake_camera timeline ====="
grep -E "PERSON|REMOVED" /tmp/fc.log
