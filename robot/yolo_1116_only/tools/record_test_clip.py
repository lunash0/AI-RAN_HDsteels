#!/usr/bin/env python3
"""Record the camera JPEG exactly as the scenario-3 YOLO server receives it (vest classifier test clip).

Subscribes to the compressed ZED topic, shrinks to WORK_WIDTH like base_scanner does for the server,
saves <out>/<seq>_<unix_ms>.jpg at --fps. Every frame is written immediately, so stopping the
container (docker stop) at any time loses nothing. Stops by itself after --max-sec.
"""
import argparse
import os
import signal
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

TOPIC = '/zed/zed_node/left/image_rect_color/compressed'
WORK_WIDTH = 672           # base_safety.WORK_WIDTH
JPEG_QUALITY = 85          # base_safety.REMOTE_JPEG_QUALITY


class Rec(Node):
    def __init__(self, a):
        super().__init__('s3_vest_rec')
        self.a, self.n, self.last, self.t0 = a, 0, 0.0, time.time()
        os.makedirs(a.out, exist_ok=True)
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(CompressedImage, a.topic, self.cb, qos)
        self.create_timer(5.0, self.report)
        print(f'recording {a.topic} -> {a.out} at {a.fps} fps (max {a.max_sec} s)', flush=True)

    def cb(self, msg):
        now = time.time()
        if now - self.last < 1.0 / self.a.fps:
            return
        data = bytes(msg.data)
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if img.shape[1] > WORK_WIDTH:      # same path as the server feed: shrink + re-encode
            h = int(round(img.shape[0] * WORK_WIDTH / img.shape[1]))
            img = cv2.resize(img, (WORK_WIDTH, h), interpolation=cv2.INTER_AREA)
            ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
            data = enc.tobytes()
        self.last = now
        with open(f'{self.a.out}/{self.n:05d}_{int(now * 1000)}.jpg', 'wb') as f:
            f.write(data)
        if self.n == 0:
            print(f'first frame saved {img.shape[1]}x{img.shape[0]}', flush=True)
        self.n += 1

    def report(self):
        el = time.time() - self.t0
        print(f'{el:6.0f} s  frames {self.n}', flush=True)
        if el > self.a.max_sec:
            print('max-sec reached, stopping', flush=True)
            raise SystemExit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--fps', type=float, default=5.0)
    ap.add_argument('--max-sec', type=float, default=600.0)
    ap.add_argument('--topic', default=TOPIC)
    a = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    rclpy.init()
    node = Rec(a)
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    print(f'stopped: {node.n} frames in {a.out}', flush=True)


if __name__ == '__main__':
    main()
