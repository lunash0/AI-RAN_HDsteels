#!/usr/bin/env python3
"""Pre-flight for the tracking feature: does mp4 encoding work in this
container, and what does model.track() cost us in FPS?

Both answers change the design, so measure before writing the feature.
"""
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from yolo_detector.image_utils import imgmsg_to_bgr

TOPIC = sys.argv[1] if len(sys.argv) > 1 else '/zed/zed_node/left/image_rect_color'
OUT = '/workspace/runs/videos'
os.makedirs(OUT, exist_ok=True)

print('=' * 60)
print('1) VideoWriter codec probe')
print('=' * 60)
frame = np.zeros((376, 672, 3), np.uint8)
cv2.putText(frame, 'codec probe', (40, 190), cv2.FONT_HERSHEY_SIMPLEX,
            1.5, (255, 255, 255), 3)
working = []
for tag in ('mp4v', 'avc1', 'H264', 'XVID', 'MJPG'):
    path = f'{OUT}/_probe_{tag}.mp4'
    try:
        w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*tag), 30.0, (672, 376))
        if not w.isOpened():
            print(f'  {tag:5s} : writer did not open')
            continue
        for _ in range(15):
            w.write(frame)
        w.release()
        size = os.path.getsize(path) if os.path.exists(path) else 0
        ok = size > 1000
        print(f'  {tag:5s} : {"OK" if ok else "EMPTY"}  ({size} bytes)')
        if ok:
            working.append(tag)
        os.remove(path)
    except Exception as exc:                               # noqa: BLE001
        print(f'  {tag:5s} : FAILED {exc}')
print('  -> usable fourcc:', working or 'NONE (need ffmpeg fallback)')

print()
print('=' * 60)
print('2) model.track() vs model.predict() on the live camera')
print('=' * 60)
from ultralytics import YOLO
model = YOLO('/workspace/models/yolo11n.pt')

rclpy.init()
node = Node('probe')
latest = {}
node.create_subscription(
    Image, TOPIC, lambda m: latest.__setitem__('m', m),
    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST))

# wait for first frame
t0 = time.time()
while 'm' not in latest and time.time() - t0 < 20:
    rclpy.spin_once(node, timeout_sec=0.2)
if 'm' not in latest:
    print('  NO FRAMES from', TOPIC)
    rclpy.shutdown(); sys.exit(1)


def bench(mode, seconds=10.0):
    n = 0
    ids_seen = set()
    t_end = time.time() + seconds
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.02)
        msg = latest.pop('m', None)
        if msg is None:
            continue
        img = imgmsg_to_bgr(msg)
        if mode == 'track':
            r = model.track(img, persist=True, tracker='bytetrack.yaml',
                            conf=0.5, classes=[0], device='0', verbose=False)[0]
            if r.boxes is not None and r.boxes.id is not None:
                ids_seen.update(int(i) for i in r.boxes.id.tolist())
        else:
            r = model.predict(img, conf=0.5, classes=[0], device='0',
                              verbose=False)[0]
        n += 1
    return n / seconds, ids_seen


try:
    fps_p, _ = bench('predict')
    print(f'  predict : {fps_p:5.2f} FPS')
except Exception as exc:                                   # noqa: BLE001
    print('  predict FAILED:', exc)

try:
    fps_t, ids = bench('track')
    print(f'  track   : {fps_t:5.2f} FPS   track IDs seen: {sorted(ids) or "none"}')
    print(f'  -> {"OK (>=15 FPS)" if fps_t >= 15 else "TOO SLOW (<15 FPS) -> use nearest-bbox fallback"}')
except Exception as exc:                                   # noqa: BLE001
    print('  track FAILED:', exc)
    print('  -> must use nearest-bbox fallback')

rclpy.shutdown()
