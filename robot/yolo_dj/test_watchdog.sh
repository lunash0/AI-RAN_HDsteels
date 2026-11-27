#!/bin/bash
# Camera-watchdog proof: the person NEVER appears, so the only thing that can
# stop the scan is the 1.0 s camera watchdog.  We scan for a while, hard-kill
# the publisher, and check that the scanner stops within ~1 s.
export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30
export YOLO_CONFIG_DIR=/workspace/.ultralytics
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
cd /workspace/ros2_ws

ros2 run yolo_detector fake_camera --topic /cam/image \
    --person-after 99999 --rate 15 >/tmp/fc.log 2>&1 &
ros2 run yolo_detector person_scanner --input-topic /cam/image >/tmp/ps.log 2>&1 &
PS=$!

sleep 35
echo "===== KILLING CAMERA at $(date +%T.%3N) ====="
pkill -9 -f fake_camera
sleep 6
echo "===== scanner log tail ====="
tail -14 /tmp/ps.log
echo "===== watchdog lines ====="
grep -nE "WATCHDOG|STOP issued|DRY-RUN\] would cancel" /tmp/ps.log
kill -INT "$PS" 2>/dev/null
sleep 3
echo "===== final summary line ====="
grep -E "run summary" /tmp/ps.log
