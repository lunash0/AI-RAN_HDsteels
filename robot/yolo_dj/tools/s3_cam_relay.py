#!/usr/bin/env python3
"""Scenario 3 camera relay (2026-10-16) -- small JPEGs for the scenario-3 WMC camera windows.

smc3 WMC (:8180 / :8181) shows /wmc/cam/head/compressed and /wmc/cam/wrist/compressed,
which the robot's zenoh bridge forwards to smc3. Normally the senior's onboard
wmc_server (cam_relay) publishes them; on 1116 it was stopped (2026-10-15), so the
scenario-3 WMC :8181 had no camera. This node does the same job from ~/yolo:

  head : /zed/zed_node/left/image_rect_color/compressed  -> 640 px, 5 Hz, q75  (~25 KB/frame)
  wrist: /camera_right/camera_right/color/image_rect_raw/compressed -> 424 px, 3 Hz, q75

It YIELDS: when anybody else also publishes the output topic (the senior's wmc_server
started again), it stops publishing that camera and resumes only when it is alone.
Raw images stay on the robot; only the small JPEGs cross 5G.
"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

CAMS = {
    'head': {'src': '/zed/zed_node/left/image_rect_color/compressed', 'width': 640, 'hz': 5.0, 'quality': 75},
    'wrist': {'src': '/camera_right/camera_right/color/image_rect_raw/compressed', 'width': 424, 'hz': 3.0,
              'quality': 75},
}
YIELD_CHECK_SEC = 2.0


class Relay(Node):
    def __init__(self):
        super().__init__('s3_cam_relay')
        self.cams = {}
        for name, c in CAMS.items():
            out = f'/wmc/cam/{name}/compressed'
            st = dict(c, out=out, last=0.0, sent=0, yielding=True,   # silent until the first check (2 s)
                      pub=self.create_publisher(CompressedImage, out, qos_profile_sensor_data))
            self.cams[name] = st
            self.create_subscription(CompressedImage, c['src'], lambda m, n=name: self._on(n, m),
                                     qos_profile_sensor_data)
            self.get_logger().info(f'{name}: {c["src"]} -> {out} ({c["width"]} px, {c["hz"]} Hz, q{c["quality"]})')
        self.create_timer(YIELD_CHECK_SEC, self._check_yield)
        self.create_timer(30.0, self._stats)

    def _check_yield(self):
        for name, st in self.cams.items():
            others = self.count_publishers(st['out']) - 1          # minus ourselves
            y = others > 0
            if y != st['yielding']:
                st['yielding'] = y
                self.get_logger().warn(
                    f'{name}: {"another publisher on " + st["out"] + " -- YIELDING (not publishing)" if y else "alone again -- publishing"}')

    def _stats(self):
        self.get_logger().info(' | '.join(f'{n}: sent {st["sent"]}{" (yielding)" if st["yielding"] else ""}'
                                          for n, st in self.cams.items()))

    def _on(self, name, msg):
        st = self.cams[name]
        now = time.monotonic()
        if st['yielding'] or now - st['last'] < 1.0 / st['hz']:
            return
        st['last'] = now
        try:
            img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                return
            if img.shape[1] > st['width']:
                h = int(round(img.shape[0] * st['width'] / img.shape[1]))
                img = cv2.resize(img, (st['width'], h), interpolation=cv2.INTER_AREA)
            ok, enc = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, st['quality']])
            if not ok:
                return
        except Exception as exc:                                   # noqa: BLE001
            self.get_logger().error(f'{name}: {exc}', throttle_duration_sec=10.0)
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = enc.tobytes()
        st['pub'].publish(out)
        st['sent'] += 1


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
