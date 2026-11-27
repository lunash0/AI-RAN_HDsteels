#!/usr/bin/env python3
"""fake_camera -- synthetic camera publisher, used ONLY to validate dry-run.

The robot's own ROS stack is not running, so there is no real camera topic to
subscribe to.  To prove that person_scanner's scan -> detect -> stop sequence
actually works, this node replays a controlled stimulus on the same topic:

    * for the first --person-after seconds it publishes a person-free frame
      (person_scanner should keep scanning, streak stays 0)
    * afterwards it publishes an image containing people
      (person_scanner should hit its 3-frame streak and stop)

This publishes only sensor_msgs/Image.  It cannot move the robot.
"""

import argparse
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from yolo_detector.image_utils import bgr_to_imgmsg


class FakeCamera(Node):

    def __init__(self, args):
        super().__init__('fake_camera')
        self._args = args

        qos = QoSProfile(depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self._pub = self.create_publisher(Image, args.topic, qos)

        person = cv2.imread(args.person_image)
        if person is None:
            raise RuntimeError(f'cannot read {args.person_image}')
        self._person = cv2.resize(person, (args.width, args.height))

        # A person-free frame: flat grey with some texture so YOLO has
        # something to chew on but finds no person.
        blank = np.full((args.height, args.width, 3), 128, np.uint8)
        cv2.rectangle(blank, (40, 40), (args.width - 40, args.height - 40),
                      (90, 90, 90), 6)
        cv2.putText(blank, 'NO PERSON', (60, args.height // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.4, (60, 60, 60), 3)
        self._blank = blank

        self._t0 = time.monotonic()
        self._switched = False
        self._cleared = False
        self.create_timer(1.0 / args.rate, self._tick)
        self.get_logger().info(
            f'fake_camera publishing {args.width}x{args.height} @ {args.rate}Hz '
            f'on {args.topic}; person appears after {args.person_after}s')

    def _tick(self):
        elapsed = time.monotonic() - self._t0
        until = self._args.person_until
        person_now = elapsed >= self._args.person_after and (
            until <= 0.0 or elapsed < until)
        if person_now and not self._switched:
            self._switched = True
            self.get_logger().warn(
                f'--- t={elapsed:.1f}s: switching to PERSON frames ---')
        if self._switched and not person_now and not self._cleared:
            self._cleared = True
            self.get_logger().warn(
                f'--- t={elapsed:.1f}s: person REMOVED ---')
        img = self._person if person_now else self._blank
        msg = bgr_to_imgmsg(img, frame_id='fake_camera')
        msg.header.stamp = self.get_clock().now().to_msg()
        self._pub.publish(msg)


def main(args=None):
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default='/zed/zed_node/left/image_rect_color')
    p.add_argument('--person-image', default='/workspace/assets/bus.jpg')
    p.add_argument('--person-after', type=float, default=12.0)
    p.add_argument('--person-until', type=float, default=0.0,
                   help='remove the person again at this time '
                        '(0 = person stays forever). Lets the resume path be '
                        'tested deterministically.')
    p.add_argument('--rate', type=float, default=15.0)
    p.add_argument('--width', type=int, default=640)
    p.add_argument('--height', type=int, default=480)
    parsed = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init(args=args)
    node = None
    try:
        node = FakeCamera(parsed)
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
