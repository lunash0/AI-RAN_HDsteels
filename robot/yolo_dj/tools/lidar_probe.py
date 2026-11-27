#!/usr/bin/env python3
"""lidar_probe -- READ-ONLY look at /scan through the phase-2 logic.

Subscribes to /scan for a few seconds and prints, per second:
  * forward-sector (+-90 deg) minimum range and its angle
  * clusters of beams closer than PROX_STOP_DIST (what WOULD trigger the stop)
  * beams below PROX_MIN_RANGE_VALID (robot body / noise -> ignored)
  * lidar distance at bearing 0 (straight ahead) with the person-window math
Never publishes. Use it BEFORE the first --follow run to find self-hits that
need PROX_SELF_HIT_MASKS_RAD, and to check a person at a tape-measured spot.

  python3 /workspace/tools/lidar_probe.py --seconds 5
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from yolo_detector import base_safety as S
from yolo_detector import lidar_follow as LF


def clusters(angles_deg, ranges, mask):
    """Group consecutive masked beams into (from_deg, to_deg, min_range, n)."""
    out = []
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        return out
    start = prev = idx[0]
    for i in idx[1:]:
        if i != prev + 1:
            seg = slice(start, prev + 1)
            out.append((angles_deg[start], angles_deg[prev], float(np.min(ranges[seg])), prev - start + 1))
            start = i
        prev = i
    seg = slice(start, prev + 1)
    out.append((angles_deg[start], angles_deg[prev], float(np.min(ranges[seg])), prev - start + 1))
    return out


class Probe(Node):
    def __init__(self, bearing_deg):
        super().__init__('lidar_probe')
        self.bearing = math.radians(bearing_deg)
        self.msg = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LaserScan, S.SCAN_TOPIC, self._cb, qos)

    def _cb(self, msg):
        self.msg = msg

    def report(self):
        m = self.msg
        if m is None:
            print('no /scan yet', flush=True)
            return
        r = np.asarray(m.ranges, dtype=np.float64)
        n = r.size
        ang = np.degrees(m.angle_min + np.arange(n) * m.angle_increment)
        front = np.abs(ang) <= math.degrees(S.PROX_SECTOR_HALF_RAD)
        finite = np.isfinite(r)
        selfhit = front & finite & (r <= S.PROX_MIN_RANGE_VALID)
        close = front & finite & (r > S.PROX_MIN_RANGE_VALID) & (r < S.PROX_STOP_DIST)
        blocked, dmin, amin = LF.proximity_check(
            r, m.angle_min, m.angle_increment, S.PROX_SECTOR_HALF_RAD,
            S.PROX_STOP_DIST, S.PROX_MIN_BEAMS,
            max(m.range_min, S.PROX_MIN_RANGE_VALID), S.PROX_SELF_HIT_MASKS_RAD)
        d0 = LF.lidar_distance_at(r, m.angle_min, m.angle_increment, self.bearing,
                                  S.LIDAR_WINDOW_HALF_RAD, S.LIDAR_PERCENTILE,
                                  max(m.range_min, S.PROX_MIN_RANGE_VALID),
                                  S.FOLLOW_MAX_DIST, S.LIDAR_MIN_VALID_BEAMS)
        print(f'--- beams={n} frame={m.header.frame_id} range=[{m.range_min:.2f},{m.range_max:.1f}] '
              f'finite_front={int(np.sum(front & finite))}/{int(np.sum(front))}')
        print(f'front min      : {dmin:.2f} m @ {math.degrees(amin):+.1f} deg   '
              f'-> proximity_check says {"BLOCKED" if blocked else "clear"}')
        print(f'dist @ {math.degrees(self.bearing):+.0f} deg : '
              f'{"%.2f m" % d0 if d0 is not None else "None (fewer than 3 valid beams)"}')
        c_self = clusters(ang, r, selfhit)
        print(f'self/noise (<={S.PROX_MIN_RANGE_VALID} m, ignored): '
              + (', '.join(f'{a:+.0f}..{b:+.0f} deg min {mn:.2f} ({k})' for a, b, mn, k in c_self) or 'none'))
        c_close = clusters(ang, r, close)
        print(f'< {S.PROX_STOP_DIST:.2f} m ahead (would stop if >= {S.PROX_MIN_BEAMS} adjacent): '
              + (', '.join(f'{a:+.0f}..{b:+.0f} deg min {mn:.2f} ({k} beams)' for a, b, mn, k in c_close) or 'none'))
        sys.stdout.flush()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--seconds', type=float, default=5.0)
    p.add_argument('--bearing-deg', type=float, default=0.0,
                   help='report the person-window distance at this bearing')
    a = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Probe(a.bearing_deg)
    t_end = time.monotonic() + a.seconds
    t_rep = 0.0
    try:
        while rclpy.ok() and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - t_rep >= 1.0:
                t_rep = time.monotonic()
                node.report()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
