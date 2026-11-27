#!/usr/bin/env python3
"""yolo_node -- generic YOLO detector (PLAN.md step 3).

sensor_msgs/Image -> cv_bridge -> YOLO -> vision_msgs/Detection2DArray
                                       -> annotated sensor_msgs/Image

Parameters: model_path, conf (0.25), device (0), input_topic, imgsz (640).
Subscription QoS is depth=1 / BEST_EFFORT (camera standard) and inference runs
on its own thread, so if a new frame arrives mid-inference the older one is
dropped and only the newest is processed.

This node never commands the robot.  It is purely a perception node.
"""

import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from sensor_msgs.msg import Image
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)

from yolo_detector.image_utils import bgr_to_imgmsg, imgmsg_to_bgr


class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')
        self.declare_parameter('model_path', '/workspace/models/yolo11n.pt')
        self.declare_parameter('conf', 0.25)
        # dynamic_typing: `device` may legitimately be written as 0 (GPU index)
        # or as 'cpu'.  Without this, `-p device:=0` is parsed as INTEGER and
        # clashes with a STRING declaration, which kills the node at startup.
        self.declare_parameter(
            'device', '0', ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('input_topic',
                               '/zed/zed_node/left/image_rect_color')
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('publish_annotated', True)

        g = self.get_parameter
        self._conf = float(g('conf').value)
        self._device = str(g('device').value)
        self._imgsz = int(g('imgsz').value)
        self._annotate = bool(g('publish_annotated').value)
        topic = str(g('input_topic').value)
        model_path = str(g('model_path').value)

        from ultralytics import YOLO
        self.get_logger().info(f'loading model {model_path} on device {self._device}')
        self._model = YOLO(model_path)

        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image, topic, self._on_image, qos)
        self._pub_det = self.create_publisher(
            Detection2DArray, '/yolo/detections', 10)
        self._pub_img = self.create_publisher(
            Image, '/yolo/image_annotated', 1)

        self._latest = None
        self._lock = threading.Lock()
        self._running = True
        self._count = 0
        self._t0 = None
        threading.Thread(target=self._loop, daemon=True).start()
        self.get_logger().info(f'yolo_node ready, subscribed to {topic}')

    def _on_image(self, msg):
        with self._lock:
            self._latest = msg

    def _loop(self):
        while self._running:
            with self._lock:
                msg, self._latest = self._latest, None
            if msg is None:
                time.sleep(0.005)
                continue
            try:
                frame = imgmsg_to_bgr(msg)
                res = self._model.predict(frame, imgsz=self._imgsz,
                                          conf=self._conf, device=self._device,
                                          verbose=False)[0]
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().error(f'inference failed: {exc}')
                continue

            arr = Detection2DArray()
            arr.header = msg.header
            names = res.names
            for b in res.boxes:
                d = Detection2D()
                d.header = msg.header
                x1, y1, x2, y2 = b.xyxy[0].tolist()
                bb = BoundingBox2D()
                bb.center.position.x = (x1 + x2) / 2.0
                bb.center.position.y = (y1 + y2) / 2.0
                bb.center.theta = 0.0
                bb.size_x = float(x2 - x1)
                bb.size_y = float(y2 - y1)
                d.bbox = bb
                hyp = ObjectHypothesisWithPose()
                cls = int(b.cls.item())
                hyp.hypothesis.class_id = str(names.get(cls, cls))
                hyp.hypothesis.score = float(b.conf.item())
                d.results.append(hyp)
                arr.detections.append(d)
            self._pub_det.publish(arr)

            if self._annotate:
                try:
                    out = bgr_to_imgmsg(res.plot())
                    out.header = msg.header
                    self._pub_img.publish(out)
                except Exception as exc:                   # noqa: BLE001
                    self.get_logger().error(f'annotate failed: {exc}')

            self._count += 1
            now = time.monotonic()
            if self._t0 is None:
                self._t0 = now
            elif now - self._t0 >= 5.0:
                self.get_logger().info(
                    f'{self._count / (now - self._t0):.1f} FPS, '
                    f'{len(arr.detections)} det in last frame')
                self._count, self._t0 = 0, now

    def destroy_node(self):
        self._running = False
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = YoloNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
