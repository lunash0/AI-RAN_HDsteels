#!/usr/bin/env python3
"""Print the lidar objects base_scanner's cluster method sees (2026-10-14).

Read-only: subscribes to /scan once, cuts the front half into objects with the
same constants as base_scanner, and prints bearing / range / width / where it
would land in the 672-px working image (head at rest). Objects narrower than
CLUSTER_MAX_WIDTH are person candidates.

  docker run --rm --network host --entrypoint bash -v ~/yolo:/workspace <image> -lc \
    "source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=30 \
     PYTHONPATH=/workspace/ros2_ws/src/yolo_detector; /opt/venv/bin/python /workspace/tools/cluster_probe.py"
"""
import math
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from yolo_detector import base_safety as S
from yolo_detector import lidar_follow as LF


def main():
    rclpy.init()
    node = rclpy.create_node('cluster_probe')
    got = {}
    node.create_subscription(LaserScan, S.SCAN_TOPIC, lambda m: got.setdefault('s', m),
                             qos_profile_sensor_data)
    t0 = time.time()
    while 's' not in got and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.2)
    sc = got.get('s')
    if sc is None:
        print('no /scan within 5 s')
        return
    r_min = max(sc.range_min, S.PROX_MIN_RANGE_VALID)
    cl = LF.scan_clusters(sc.ranges, sc.angle_min, sc.angle_increment, r_min,
                          S.FOLLOW_MAX_DIST, S.CLUSTER_HALF_RAD, S.CLUSTER_JUMP_ABS,
                          S.CLUSTER_JUMP_REL, S.CLUSTER_MAX_GAP, S.CLUSTER_MIN_POINTS)
    R, p = LF.camera_pose(0.0, 0.0, 0.0, S.URDF_ARM_BASE_XYZ, S.URDF_HEAD1_XYZ,
                          S.URDF_HEAD2_XYZ, S.URDF_CAM_XYZ, S.URDF_OPTICAL_RPY)
    print(f'{len(cl)} objects in the front +-{math.degrees(S.CLUSTER_HALF_RAD):.0f} deg '
          f'(<= {S.FOLLOW_MAX_DIST:.1f} m)')
    for xs, ys in sorted(cl, key=lambda c: -math.atan2(np.mean(c[1]), np.mean(c[0]))):
        mx, my = float(np.mean(xs)), float(np.mean(ys))
        w = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])
        u = LF.project_u(xs, ys, S.LIDAR_PLANE_Z, R, p, S.CAM_FX, S.CAM_CX)
        u = u[np.isfinite(u)]
        cols = f'u {u.min():6.0f}..{u.max():6.0f}' if u.size else 'u   (behind)'
        tag = 'candidate' if w <= S.CLUSTER_MAX_WIDTH else 'too wide'
        print(f'  {math.degrees(math.atan2(my, mx)):+6.1f} deg  {math.hypot(mx, my):5.2f} m  '
              f'width {w:4.2f} m  {len(xs):3d} beams  {cols}  {tag}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
