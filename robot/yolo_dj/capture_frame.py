#!/usr/bin/env python3
"""Grab one frame off a live camera topic and save it raw + YOLO-annotated.

Used in Gate 5 so we can *see* what the gripper camera is actually pointed at.
If person_scanner reports no detection, this tells us whether the problem is
the detector or simply that nobody is in this camera's field of view.
"""
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from yolo_detector.image_utils import imgmsg_to_bgr

topic = sys.argv[1]
out = sys.argv[2]

rclpy.init()
node = Node('capture_frame')
got = {}


def cb(msg):
    got.setdefault('f', imgmsg_to_bgr(msg))
    got.setdefault('enc', msg.encoding)


node.create_subscription(
    Image, topic, cb,
    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST))

t0 = time.time()
while 'f' not in got and time.time() - t0 < 25:
    rclpy.spin_once(node, timeout_sec=0.2)

if 'f' not in got:
    print('NO FRAME RECEIVED from', topic)
else:
    frame = got['f']
    cv2.imwrite(out, frame)
    print(f'saved {out}  shape={frame.shape}  encoding={got["enc"]}')
    from ultralytics import YOLO
    res = YOLO('/workspace/models/yolo11n.pt').predict(
        frame, conf=0.25, device='0', verbose=False)[0]
    cv2.imwrite(out.replace('.jpg', '_annot.jpg'), res.plot())
    dets = [(res.names[int(b.cls.item())], round(float(b.conf.item()), 3))
            for b in res.boxes]
    print('detections @conf0.25:', dets if dets else 'NONE')
    persons = [d for d in dets if d[0] == 'person' and d[1] >= 0.5]
    print('persons @conf>=0.5 (what person_scanner uses):',
          persons if persons else 'NONE')

rclpy.shutdown()
