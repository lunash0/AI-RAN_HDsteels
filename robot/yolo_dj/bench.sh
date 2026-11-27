#!/bin/bash
# Sustained YOLO load, used only so the host can sample tegrastats against it.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws
ros2 run yolo_detector fake_camera --topic /cam/image --person-after 0 --rate 60 \
    >/tmp/fc.log 2>&1 &
exec ros2 run yolo_detector yolo_node --ros-args \
    -p input_topic:=/cam/image -p model_path:=/workspace/models/yolo11n.pt \
    -p device:=0 -p conf:=0.25 -p imgsz:=640
