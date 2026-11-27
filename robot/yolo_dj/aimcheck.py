#!/usr/bin/env python3
"""Aim check: sample the camera for N seconds and report how reliably a person
is detected, using person_scanner's exact criteria (class 0, conf >= 0.5).

person_scanner needs 3 CONSECUTIVE hits. This tells us the per-frame hit rate
and the longest consecutive run, which is what actually decides whether the
scanner can ever confirm.
"""
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from ultralytics import YOLO

from yolo_detector.image_utils import imgmsg_to_bgr

topic = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 12.0
outdir = sys.argv[3] if len(sys.argv) > 3 else '/workspace/runs'

model = YOLO('/workspace/models/yolo11n.pt')
rclpy.init()
node = Node('aimcheck')
latest = {}
node.create_subscription(
    Image, topic, lambda m: latest.__setitem__('m', m),
    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST))

total = hits = 0
streak = best_streak = 0
best_frame = None
best_conf = 0.0
last_frame = None

t0 = time.time()
while time.time() - t0 < secs:
    rclpy.spin_once(node, timeout_sec=0.1)
    msg = latest.pop('m', None)
    if msg is None:
        continue
    frame = imgmsg_to_bgr(msg)
    last_frame = frame
    res = model.predict(frame, conf=0.5, classes=[0], device='0',
                        verbose=False)[0]
    total += 1
    confs = [float(b.conf.item()) for b in res.boxes]
    if confs:
        hits += 1
        streak += 1
        best_streak = max(best_streak, streak)
        if max(confs) > best_conf:
            best_conf, best_frame = max(confs), res.plot()
    else:
        streak = 0

print(f'frames sampled      : {total}')
print(f'frames with person  : {hits}'
      + (f'  ({100.0*hits/total:.1f}%)' if total else ''))
print(f'longest consecutive : {best_streak}   (person_scanner needs 3)')
print(f'best confidence     : {best_conf:.3f}')
if best_frame is not None:
    p = f'{outdir}/aimcheck_best.jpg'
    cv2.imwrite(p, best_frame)
    print('saved best detection ->', p)
if last_frame is not None:
    p = f'{outdir}/aimcheck_last.jpg'
    cv2.imwrite(p, last_frame)
    print('saved last raw frame ->', p)
print('VERDICT:', 'OK - scanner can confirm' if best_streak >= 3
      else 'NOT ENOUGH - need >=3 consecutive frames')
rclpy.shutdown()
