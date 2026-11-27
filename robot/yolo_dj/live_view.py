#!/usr/bin/env python3
"""live_view -- watch the scan and the detection at the same time.

READ-ONLY. This node subscribes only; it never publishes anything and can
never move the robot. Safe to run alongside base_scanner.

Two output modes:
  GUI  (default)  cv2 window on $DISPLAY -- view it through noVNC in a browser
  --no-gui        one live status line on the terminal, no X needed

It shows the ZED image with person boxes, plus a HUD carrying the two things
you otherwise cannot see together: how far the base has turned (from /odom)
and how close the detector is to its 3-frame confirmation.
"""

import argparse
import math
import os
import signal
import sys
import time
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, LaserScan
from std_msgs.msg import String
import json

from yolo_detector.image_utils import downscale_to_width, imgmsg_to_bgr
from yolo_detector import base_safety as S
from yolo_detector import lidar_follow as LF

HARD_LIMIT_DEG = 90.0
TURNAROUND_DEG = 80.0
GAUGE_RANGE_DEG = 180.0  # display range; tracking is not bounded by +-90
CONF = 0.50
STREAK_NEEDED = 3
# must match base_safety.RESUME_AFTER_CLEAR_SEC so the banner
# tells the same story as the scanner
RESUME_AFTER_CLEAR = 2.0


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class LiveView(Node):
    def __init__(self, args):
        super().__init__('live_view')
        self.args = args
        self.overlay_mode = args.viewer == 'overlay'
        self.ov = None          # last base_scanner overlay (dict), overlay mode
        self.ov_t = None
        if not self.overlay_mode:
            from ultralytics import YOLO
            self.model = YOLO(args.model)

        self.frame = None
        self.enc = ''
        self.yaw0 = None
        self.yaw_last = None
        self.accum = 0.0
        self.odom_seen = False
        self.streak = 0
        self.fps = 0.0
        self._n = 0
        self._t0 = None
        self.confirmed = False
        self.last_person = None
        # phase 2 (lidar following) -- display only, mirrors base_safety
        self.scan = None
        self.scan_t = None
        self.dist = None
        self.prox_min = math.inf
        self.prox_angle = 0.0
        self.prox_blocked = False

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        if self.overlay_mode:
            # 2026-10-16: the camera's JPEG + base_scanner's boxes -- no raw image, no YOLO here
            self.create_subscription(CompressedImage, S.REMOTE_IMAGE_TOPIC, self._img, qos)
            self.create_subscription(String, S.S3_OVERLAY_TOPIC, self._overlay, 10)
        else:
            self.create_subscription(Image, args.input_topic, self._img, qos)
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(LaserScan, S.SCAN_TOPIC, self._scan, qos)
        self.cam_info = None    # (fx, cx, width), native resolution
        self.create_subscription(CameraInfo, S.CAMERA_INFO_TOPIC, self._caminfo, qos)

    def _caminfo(self, msg):
        if msg.k[0] > 0.0 and msg.width > 0:
            self.cam_info = (float(msg.k[0]), float(msg.k[2]), int(msg.width))

    def _img(self, msg):
        self.frame = msg
        self.enc = msg.format if self.overlay_mode else msg.encoding

    def _overlay(self, msg):
        try:
            self.ov, self.ov_t = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def tick_overlay(self):
        """Overlay mode: draw what base_scanner decided; nothing is computed here."""
        msg, self.frame = self.frame, None
        if msg is None:
            return None
        raw = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if raw is None:
            return None
        img = downscale_to_width(raw, S.WORK_WIDTH)
        now_m = time.monotonic()
        ov = self.ov if (self.ov_t is not None and now_m - self.ov_t <= 0.6) else None
        persons = []
        if ov:
            k = img.shape[1] / float(ov.get('w') or img.shape[1])
            lock = ov.get('lock')
            for x1, y1, x2, y2, conf, tid in ov.get('persons') or []:
                p1, p2 = (int(x1 * k), int(y1 * k)), (int(x2 * k), int(y2 * k))
                locked = lock is not None and tid == lock
                col = (0, 220, 0) if locked else (0, 165, 255)
                cv2.rectangle(img, p1, p2, col, 4 if locked else 2)
                lbl = f"{'LOCK ' if locked else ''}id {tid} {conf:.2f}"
                cv2.putText(img, lbl, (p1[0], max(16, p1[1] - 6)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, col, 2)
                persons.append((conf, [x1, y1, x2, y2]))
            self.dist = ov.get('dist')
            self.fps = ov.get('fps') or 0.0
        else:
            self.dist = None
        st = (ov or {}).get('state') or 'no data from base_scanner'
        coord = (ov or {}).get('coord') or '-'
        banner = f'S3 coord={coord}  scanner={st}'
        if ov and ov.get('lock') is not None:
            banner += f"  locked id {ov['lock']}"
        col = ((0, 0, 255) if self.prox_blocked else
               (0, 160, 0) if coord == 'track' else (120, 120, 0) if ov else (80, 80, 80))
        return self._hud(img, persons, banner=(banner, col)), persons

    def _scan(self, msg):
        self.scan = msg
        self.scan_t = time.monotonic()
        blocked, dmin, amin = LF.proximity_check(
            msg.ranges, msg.angle_min, msg.angle_increment,
            S.PROX_SECTOR_HALF_RAD, S.PROX_STOP_DIST, S.PROX_MIN_BEAMS,
            max(msg.range_min, S.PROX_MIN_RANGE_VALID), S.PROX_SELF_HIT_MASKS_RAD)
        self.prox_blocked, self.prox_min, self.prox_angle = blocked, dmin, amin

    def _odom(self, msg):
        y = yaw_from_quat(msg.pose.pose.orientation)
        self.odom_seen = True
        if self.yaw0 is None:
            self.yaw0 = self.yaw_last = y
        else:
            self.accum += wrap_pi(y - self.yaw_last)
            self.yaw_last = y

    # ------------------------------------------------------------------ HUD
    def _hud(self, img, persons, banner=None):
        h, w = img.shape[:2]
        pad = np.zeros((180, w, 3), np.uint8)
        pad[:] = (24, 24, 24)
        out = np.vstack([img, pad])
        y0 = h

        deg = math.degrees(self.accum)

        # Banner mirrors the scanner's own state machine: confirmed -> HOLDING,
        # and once the person has been gone long enough the scan resumes.
        if self.confirmed:
            clear = (time.monotonic() - self.last_person) if self.last_person else 0.0
            if persons:
                txt, col = 'PERSON CONFIRMED -- BASE HOLDING', (0, 0, 255)
            else:
                left = max(0.0, RESUME_AFTER_CLEAR - clear)
                txt = f'PERSON GONE -- RESUMING IN {left:0.1f}s'
                col = (0, 140, 220)
        elif persons:
            txt, col = f'PERSON SEEN  streak {self.streak}/{STREAK_NEEDED}', (0, 165, 255)
        else:
            txt, col = 'SCANNING -- no person', (0, 200, 0)
        if banner is not None:
            txt, col = banner
        if self.prox_blocked:
            txt = (f'PROXIMITY STOP  {self.prox_min:.2f} m @ '
                   f'{math.degrees(self.prox_angle):+.0f} deg  (< {S.PROX_STOP_DIST:.2f} m)')
            col = (0, 0, 255)
        cv2.rectangle(out, (0, y0), (w, y0 + 30), col, -1)
        cv2.putText(out, txt, (10, y0 + 22), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, (255, 255, 255), 2)

        # heading gauge: -90 .. +90
        gx0, gx1, gy = 60, w - 60, y0 + 68
        cv2.line(out, (gx0, gy), (gx1, gy), (90, 90, 90), 3)

        def x_of(d):
            return int(gx0 + (d + GAUGE_RANGE_DEG) / (2 * GAUGE_RANGE_DEG)
                       * (gx1 - gx0))

        for d, c, lbl in ((-180, (90, 90, 90), '-180'),
                          (-90, (0, 0, 220), '-90'), (-80, (0, 140, 220), '-80'),
                          (0, (140, 140, 140), '0'),
                          (80, (0, 140, 220), '+80'), (90, (0, 0, 220), '+90'),
                          (180, (90, 90, 90), '+180')):
            x = x_of(d)
            cv2.line(out, (x, gy - 10), (x, gy + 10), c, 2)
            cv2.putText(out, lbl, (x - 12, gy + 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, c, 1)

        mx = x_of(max(-GAUGE_RANGE_DEG, min(GAUGE_RANGE_DEG, deg)))
        cv2.circle(out, (mx, gy), 9, (0, 255, 255), -1)
        cv2.circle(out, (mx, gy), 9, (0, 0, 0), 2)

        cv2.putText(out, f'absolute heading {deg:+7.2f} deg', (gx0, gy - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        odom_txt = 'odom OK' if self.odom_seen else 'NO ODOM'
        cv2.putText(out, f'{odom_txt}   {"scanner" if self.overlay_mode else "YOLO"} {self.fps:4.1f} FPS   '
                         f'{self.enc}  conf>={CONF}',
                    (gx0, y0 + 138), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (200, 200, 200), 1)
        # phase 2 line: lidar distance to the person, target band, proximity minimum
        if self.scan is None:
            ltxt = 'lidar: NO /scan'
            lcol = (0, 0, 255)
        else:
            d = f'{self.dist:.2f} m' if self.dist is not None else '---'
            ltxt = (f'lidar dist {d}   target {S.FOLLOW_TARGET_DIST_DEFAULT:.2f}'
                    f'+-{S.FOLLOW_DIST_DEADBAND:.2f}   prox min {self.prox_min:.2f} m @ '
                    f'{math.degrees(self.prox_angle):+.0f}   stop<{S.PROX_STOP_DIST:.2f}')
            lcol = (0, 0, 255) if self.prox_blocked else (0, 255, 255)
        cv2.putText(out, ltxt, (gx0, y0 + 166), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    lcol, 1)
        return out

    def tick(self):
        msg, self.frame = self.frame, None
        if msg is None:
            return None
        img = downscale_to_width(imgmsg_to_bgr(msg), S.WORK_WIDTH)   # same working width as base_scanner
        res = self.model.predict(img, conf=CONF, classes=[0],
                                 device=self.args.device, verbose=False)[0]
        persons = [(float(b.conf.item()), b.xyxy[0].tolist())
                   for b in res.boxes]

        now_m = time.monotonic()
        if persons:
            self.last_person = now_m
            self.streak += 1
            if self.streak >= STREAK_NEEDED:
                self.confirmed = True
        else:
            self.streak = 0
            if (self.confirmed and self.last_person
                    and now_m - self.last_person >= RESUME_AFTER_CLEAR):
                self.confirmed = False

        # lidar distance of the best person (display only; same math as base_scanner)
        self.dist = None
        if persons and self.scan is not None and self.scan_t is not None \
                and now_m - self.scan_t < S.CAM_SCAN_MAX_SKEW_SEC:
            # same rule as base_scanner: the LEFTMOST person is the target
            _, (bx1, _, bx2, _) = LF.select_person([(c, b, None) for c, b in persons])[:2]
            ci = self.cam_info or (S.CAM_FX, S.CAM_CX, S.CAM_FALLBACK_WIDTH)
            fx, cx = LF.scale_intrinsics(ci[0], ci[1], ci[2], img.shape[1])
            bearing = LF.bearing_from_bbox(bx1, bx2, fx, cx)
            sc = self.scan
            r_min = max(sc.range_min, S.PROX_MIN_RANGE_VALID)
            # same as base_scanner --dist-method cluster (head assumed at rest:
            # display only), window as the fallback
            R, p = LF.camera_pose(0.0, 0.0, 0.0, S.URDF_ARM_BASE_XYZ, S.URDF_HEAD1_XYZ,
                                  S.URDF_HEAD2_XYZ, S.URDF_CAM_XYZ, S.URDF_OPTICAL_RPY)
            cl = LF.scan_clusters(sc.ranges, sc.angle_min, sc.angle_increment, r_min,
                                  S.FOLLOW_MAX_DIST, S.CLUSTER_HALF_RAD, S.CLUSTER_JUMP_ABS,
                                  S.CLUSTER_JUMP_REL, S.CLUSTER_MAX_GAP, S.CLUSTER_MIN_POINTS)
            m = LF.associate_person(
                cl, bx1, bx2,
                lambda xs, ys: LF.project_u(xs, ys, S.LIDAR_PLANE_Z, R, p, fx, cx),
                None, S.CLUSTER_MIN_INSIDE, S.CLUSTER_MAX_WIDTH, S.CLUSTER_MARGIN_PX,
                S.CLUSTER_GATE, S.CLUSTER_MERGE_DIST)
            if m is not None:
                self.dist = math.hypot(m[0], m[1])
            else:
                self.dist = LF.lidar_distance_at(
                    sc.ranges, sc.angle_min, sc.angle_increment, bearing,
                    S.LIDAR_WINDOW_HALF_RAD, S.LIDAR_PERCENTILE, r_min,
                    S.FOLLOW_MAX_DIST, S.LIDAR_MIN_VALID_BEAMS)

        for conf, (x1, y1, x2, y2) in persons:
            p1, p2 = (int(x1), int(y1)), (int(x2), int(y2))
            cv2.rectangle(img, p1, p2, (0, 165, 255), 2)
            cv2.putText(img, f'person {conf:.2f}', (p1[0], max(14, p1[1] - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)

        self._n += 1
        now = time.monotonic()
        if self._t0 is None:
            self._t0 = now
        elif now - self._t0 >= 1.0:
            self.fps = self._n / (now - self._t0)
            self._n, self._t0 = 0, now
        return self._hud(img, persons), persons


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--input-topic',
                   default='/zed/zed_node/left/image_rect_color')
    p.add_argument('--model', default='/workspace/models/yolo11n.pt')
    p.add_argument('--device', default='0')
    p.add_argument('--no-gui', action='store_true')
    p.add_argument('--viewer', choices=('yolo', 'overlay'), default='yolo',
                   help='overlay = draw base_scanner boxes (scenario 3), no YOLO in the viewer')
    p.add_argument('--seconds', type=float, default=0.0,
                   help='exit after N seconds (0 = run forever)')
    p.add_argument('--record', action='store_true',
                   help='save the annotated view to '
                        '/workspace/runs/videos/YYYYMMDD_HHMMSS.mp4')
    p.add_argument('--record-dir', default='/workspace/runs/videos')
    args = p.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = LiveView(args)
    win = 'AI Worker -- base scan + person detection (READ ONLY)'
    if not args.no_gui:
        # Fall back to the terminal rather than dying: the viewer is launched
        # automatically alongside the scanner, and a missing X display must
        # never take the scan down with it.
        try:
            cv2.namedWindow(win, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(win, 1000, 730)
        except Exception as exc:                           # noqa: BLE001
            print(f'[live_view] no GUI available ({exc}); '
                  f'falling back to --no-gui', flush=True)
            args.no_gui = True

    # --- recorder -------------------------------------------------------
    # mp4v is the only fourcc that actually encodes in this container: h264 /
    # avc1 need a hardware encoder device that is not present, and the writer
    # silently refuses to open. Verified by probe_track_codec.py.
    rec = {'w': None, 'path': None, 'frames': 0, 't0': None}

    def close_recorder():
        if rec['w'] is not None:
            rec['w'].release()
            rec['w'] = None
            dur = max(1e-6, time.monotonic() - rec['t0'])
            print(f"\n[live_view] recorded {rec['frames']} frames "
                  f"({dur:.1f}s, {rec['frames']/dur:.1f} FPS) -> {rec['path']}",
                  flush=True)

    def open_recorder(w, h, fps):
        os.makedirs(args.record_dir, exist_ok=True)
        path = os.path.join(
            args.record_dir, datetime.now().strftime('%Y%m%d_%H%M%S') + '.mp4')
        vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'),
                             float(fps), (w, h))
        if not vw.isOpened():
            print('[live_view] ERROR: VideoWriter would not open; not recording',
                  flush=True)
            return
        rec.update(w=vw, path=path, frames=0, t0=time.monotonic())
        print(f'[live_view] recording {w}x{h} @ {fps:.1f} FPS -> {path}',
              flush=True)

    # A signal must not leave a truncated file behind.
    def _sig(_s, _f):
        raise KeyboardInterrupt
    try:
        signal.signal(signal.SIGTERM, _sig)
    except (ValueError, OSError):
        pass

    t_end = time.time() + args.seconds if args.seconds > 0 else None
    last_draw = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.overlay_mode:
                # ~10 Hz is plenty for a human; the rest of the CPU stays with the robot
                if time.monotonic() - last_draw < 0.1:
                    continue
                last_draw = time.monotonic()
                r = node.tick_overlay()
            else:
                r = node.tick()
            if r is None:
                if t_end and time.time() > t_end:
                    break
                continue
            canvas, persons = r

            if args.record:
                if rec['w'] is None:
                    # Measure the real camera rate first so playback speed
                    # matches reality instead of a guessed constant.
                    if node.fps >= 1.0:
                        h, w = canvas.shape[:2]
                        open_recorder(w, h, node.fps)
                else:
                    rec['w'].write(canvas)
                    rec['frames'] += 1

            if args.no_gui:
                deg = math.degrees(node.accum)
                state = ('HOLDING' if node.confirmed
                         else (f'seen {node.streak}/{STREAK_NEEDED}'
                               if persons else 'scanning'))
                best = f' best={max(persons)[0]:.2f}' if persons else ''
                sys.stdout.write(
                    f'\rheading {deg:+7.2f} deg | {node.fps:4.1f} FPS | '
                    f'{state}{best}          ')
                sys.stdout.flush()
            else:
                cv2.imshow(win, canvas)
                if cv2.waitKey(1) & 0xFF == 27:
                    break
            if t_end and time.time() > t_end:
                break
    except KeyboardInterrupt:
        pass
    finally:
        close_recorder()
        print()
        if not args.no_gui:
            cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
