#!/usr/bin/env python3
"""base_scanner -- rotate the BASE in place, stop as soon as a person is seen.

Design change from person_scanner (which is kept, unmodified):
  * the base rotates, not the head. The head is never commanded at all, so the
    ZED on the head turns with the robot and the field of view follows the
    scan. That is the point of the change.
  * camera is the head ZED only.

Sequence: 0 -> +80 deg -> -80 deg -> 0, in place, at 0.15 rad/s, with a hard
abort if accumulated rotation ever exceeds +-90 deg from the starting heading.

Everything safety-related lives in base_safety.py as module constants and
cannot be overridden by any parameter or flag. Default mode is --dry-run;
--execute is required to publish anything.

Stop path follows the pattern that Gate 5 forced us to adopt on the head
version: commands FIRST, logging afterwards through _safe_log, and signals
masked for the duration so a second Ctrl-C cannot abort a stop in progress.
"""

import argparse
import json
import math
import socket
from collections import deque
import os
import signal
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState, LaserScan

from yolo_detector import base_safety as S
from yolo_detector.image_utils import downscale_to_width, imgmsg_to_bgr, shrink_jpeg
from yolo_detector import lidar_follow as LF
from yolo_detector import remote_detector as RD
try:                                    # 2026-11-15 OFL 시험용 GPU 기록 (측정 중에만 켜짐). 없어도 추적은 그대로
    from yolo_detector.gpu_meter import GpuMeter
except Exception:                       # noqa: BLE001
    GpuMeter = None

# 11-15 OFL: 측정 스크립트가 이 파일을 만들면 온디바이스 추론 동안 GPU 기록을 켜고, 지우면 끄고 결과를 로그에 남긴다
OFL_GPU_FLAGS = ('/workspace/logs/ofl_gpu_meter.on', os.path.expanduser('~/yolo/logs/ofl_gpu_meter.on'))


def _p50(xs):
    xs = sorted(xs)
    return xs[len(xs) // 2] if xs else None

try:
    from controller_manager_msgs.srv import (ListControllers,
                                             ListHardwareComponents)
    _CM_SRV = True
except Exception:                                          # noqa: BLE001
    _CM_SRV = False

WAIT_CAMERA = 'WAIT_CAMERA'
SCANNING = 'SCANNING'
# Confirm -> prove the stop -> track the person -> resume when they leave.
STOPPED_CONFIRM = 'STOPPED_CONFIRM'  # person confirmed: fully stopped, proving it
TRACKING = 'TRACKING'                # keeping the locked person centred
HOLDING = STOPPED_CONFIRM            # kept: the pre-tracking name for this phase
STOPPED = 'STOPPED'                  # terminal: watchdog, limit, signal, exception
PROX_HOLD = 'PROX_HOLD'              # phase 2: lidar sees something < PROX_STOP_DIST ahead
ESCAPE = 'ESCAPE'                    # 2026-10-12: backing off / turning away from a non-person obstacle
PASSIVE = 'S3_PASSIVE'               # 2026-10-14 scenario 3: not driving (Nav2 patrols), only reporting
ESC_BACKUP, ESC_TURN, ESC_ADVANCE = 'BACKUP', 'TURN', 'ADVANCE'
ESCAPE_PAUSE_SEC = 0.3               # zero Twist between escape phases (swerve pivots re-align; 10-19: was 0.5)


def yaw_from_quat(q):
    """Z-yaw from a geometry_msgs Quaternion."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap_pi(a):
    return math.atan2(math.sin(a), math.cos(a))


class BaseScanner(Node):

    def __init__(self, args):
        super().__init__('base_scanner')
        self._args = args
        self._dry_run = not args.execute
        self._cbg = ReentrantCallbackGroup()

        mode = ('DRY-RUN (no Twist will be published)' if self._dry_run
                else '*** EXECUTE (THE WHOLE ROBOT WILL ROTATE) ***')
        self.get_logger().info('=' * 72)
        self.get_logger().info(f'base_scanner starting -- mode: {mode}')
        for line in S.describe().splitlines():
            self.get_logger().info(line)
        self.get_logger().info('=' * 72)

        amp = math.radians(min(abs(args.scan_amplitude_deg), S.SCAN_AMPLITUDE_DEG))
        if abs(math.radians(args.scan_amplitude_deg)) > amp + 1e-9:
            self.get_logger().warn(
                f'requested scan amplitude {args.scan_amplitude_deg:.1f} deg '
                f'clamped to {math.degrees(amp):.1f} deg')
        self._amplitude = amp
        self._speed = S.check_angular_speed(S.SCAN_ANGULAR_SPEED)

        # 0 -> +A -> -A -> 0, repeating
        self._waypoints = [0.0, self._amplitude, -self._amplitude, 0.0]
        self._wp_index = 0
        self._target = 0.0

        # --- state ---
        self._state = WAIT_CAMERA
        self._lock = threading.Lock()
        self._pending_person = False       # 10-19: person confirmed during a hold/escape
        self._tick_lock = threading.Lock()   # 10-19: one control tick at a time (reentrant group overlapped ticks -> KeyError phase_t0)
        self._stop_emitted = False
        self._stop_reason = None
        self._running = True

        # yaw tracking: odom is primary, open-loop integration is the cross-check
        self._odom_yaw = None
        self._odom_yaw_start = None
        self._odom_accum = 0.0
        self._odom_last = None
        self._openloop_accum = 0.0
        self._last_cmd_w = 0.0
        self._last_tick = None
        self._odom_seen = False
        self._last_odom_mono = None
        self._odom_wz = 0.0

        # preflight: None = not started, 'running', True = ok, False = failed
        self._preflight = None
        self._pf_hw = None
        self._pf_ctrl = None

        # detection
        self._consecutive = 0
        self._latest_frame = None
        self._last_frame_mono = None
        self._first_frame_seen = False
        self._frames_in = 0
        self._infer_count = 0
        self._infer_t0 = None
        self._fps = 0.0
        # 2026-11-15 OFL 시험용 기록 (동작에는 영향 없음): 2 s 마다 로그 줄에 p50 을 붙인다
        #   추론 = 신경망 추론만 (온디바이스 ultralytics speed.inference / 엣지 서버 응답 speed.inference)
        #   1 Cycle = 입력(사진 꺼냄 / 엣지는 보내기 직전) -> 전처리 -> 추론 -> Action(_handle_detection: 대상 선택·명령) 끝
        self._ofl_infer = []
        self._ofl_cycle = []
        self._ofl_model_ms = {}            # 엣지: seq -> 서버 신경망 추론 ms
        self._gpu_meter = GpuMeter() if GpuMeter is not None else None
        self._gpu_flag_t = 0.0
        self._gpu_flag_on = False
        self._detection_report = None
        self._last_person_mono = None

        # tracking
        self._kp = float(args.track_kp)
        self._lock_id = None            # ByteTrack id we committed to
        self._err_hist = deque(maxlen=S.TRACK_ERR_WINDOW)
        self._last_err = None
        self._track_w = 0.0             # last tracking command, for slew limit
        self._confirm_at = None         # when STOPPED_CONFIRM began
        self._track_at = None           # when TRACKING began
        self._img_w = None              # WORKING width of the frames YOLO sees
        self._cam_info = None           # (fx, cx, width) from camera_info, native resolution
        self._scan_ref = 0.0   # scan angles are relative to this

        # following (phase 2, lidar distance) -- all off unless --follow
        self._follow = bool(getattr(args, 'follow', False))
        self._target_dist = float(min(S.FOLLOW_TARGET_DIST_MAX,
                                      max(S.FOLLOW_TARGET_DIST_MIN,
                                          getattr(args, 'target_dist',
                                                  S.FOLLOW_TARGET_DIST_DEFAULT))))
        self._kv = float(getattr(args, 'follow_kv', S.FOLLOW_KV_DEFAULT))
        self._latest_scan = None
        self._last_scan_mono = None
        self._scan_seen = False
        self._head_yaw = 0.0
        self._head_pitch = 0.0          # head_joint1, for the camera pose
        self._lift = 0.0                # lift_joint, for the camera pose
        self._dist_method = getattr(args, 'dist_method', S.DIST_METHOD_DEFAULT)
        self._person_xy = None          # cluster method: last (x, y) of the locked person
        self._person_xy_mono = None
        self._person_xy_id = None       # lock id that position belongs to
        self._dist_n = {'cluster': 0, 'fallback': 0}
        self._dist_log_t = 0.0
        self._last_dist = None          # lidar distance to the locked person [m]
        self._last_dist_mono = None
        self._last_bearing = None
        self._follow_v = 0.0            # last linear.x command, for slew limit
        self._last_cmd_v = 0.0
        self._prox = LF.ProximityLatch(S.PROX_RELEASE_DIST, S.PROX_RELEASE_HOLD_SEC)
        self._prox_min = math.inf
        self._prox_angle = 0.0
        self._prox_state_before = None  # state to return to when the hold clears
        self._prox_log_t = 0.0
        self._prox_hold_since = None    # when the current PROX_HOLD began
        # obstacle escape (2026-10-12)
        self._odom_xy = None            # /odom position, for escape distances
        self._openloop_dist = 0.0       # integral of |commanded linear.x|
        self._esc = None                # escape context while state == ESCAPE
        self._esc_budget = LF.EscapeBudget(S.ESCAPE_MAX_ATTEMPTS, S.ESCAPE_WINDOW_SEC)
        self._esc_budget_logged = False
        self._steer_vel = [0.0, 0.0, 0.0]
        self._odom_glitches = 0
        self._odom_skipped_steer = 0
        self._steer_move_mono = None     # 10-19: last time the swerve pivots were re-aligning
        self._odom_warn_t = 0.0
        if self._follow:
            self.get_logger().warn(
                f'FOLLOW ON -- target {self._target_dist:.2f} m, Kv {self._kv:.2f}, '
                f'vmax {S.FOLLOW_MAX_LINEAR_SPEED:.2f} m/s, proximity stop '
                f'{S.PROX_STOP_DIST:.2f} m (edge {S.PROX_STOP_EDGE_DIST:.2f} m)')
            self.get_logger().warn(
                f'PERSON DISTANCE -- {self._dist_method}'
                + (' (lidar object under the bbox, URDF camera pose; '
                   'falls back to the +-5 deg window when nothing matches)'
                   if self._dist_method == 'cluster' else ' (+-5 deg window, old method)'))

        # phase 3 (2026-10-01): YOLO on the smc3 server over 5G. local | remote | auto
        self._detector = getattr(args, 'detector', 'local')
        self._server = getattr(args, 'server', S.REMOTE_SERVER_DEFAULT).rstrip('/')
        self._remote_hz = float(getattr(args, 'remote_hz', S.REMOTE_SEND_HZ))
        self._failover = RD.Failover(S.REMOTE_OUTAGE_SEC, S.REMOTE_RECOVER_AFTER_OK,
                                     S.REMOTE_MIN_LOCAL_SEC)
        self._latest_jpeg = None          # last CompressedImage (remote path)
        self._last_jpeg_mono = None
        self._last_remote_send = 0.0
        self._remote_seq = 0
        self._remote_rtt_ms = None
        self._remote_infer_ms = None
        self._remote_bytes = 0
        self._remote_ok = 0
        self._remote_err = 0
        self._remote_last_err = ''
        self._remote_probe_t = 0.0
        self._http = None
        self._pool = None
        self._budget = RD.InflightBudget(S.REMOTE_INFLIGHT)
        self._order = RD.ResultOrder()
        self._detect_lock = threading.Lock()   # results are applied one at a time
        self._remote_stale = 0
        self._ok_at_t0 = 0
        self._session = RD.new_session_id()    # X-Session: lets the server tell a restart from stale frames
        if self._detector in ('remote', 'auto'):
            import requests                       # in the yolo image (2.32)
            self._http = requests.Session()
            self._pool = ThreadPoolExecutor(max_workers=S.REMOTE_INFLIGHT,
                                            thread_name_prefix='remote-detect')
            self.get_logger().warn(
                f'DETECTOR {self._detector.upper()} -- server {self._server}, '
                f'send <= {self._remote_hz:.0f} Hz, {S.REMOTE_INFLIGHT} requests in flight, '
                f'session {self._session}, '
                f'timeout {S.REMOTE_TIMEOUT_SEC:.2f} s, '
                f'failover to local after {S.REMOTE_OUTAGE_SEC:.1f} s outage')

        # scenario 3 (2026-10-14): s3_coord on smc3 decides when this robot drives
        self._s3 = None
        self._s3_hint = None            # handover position of the person (base_link) while told to track
        self._s3_persons = []           # [(x, y, conf, track_id)] base_link, last detection frame (11-09: + id)
        self._s3_persons_t = None
        self._s3_locked_xy = None
        self._s3_locked_t = None
        coord = getattr(args, 'coord', '') or ''
        if coord:
            if not self._follow:
                raise SystemExit('--coord needs --follow (scenario 3 drives with the lidar follow)')
            from yolo_detector.s3_link import S3Link
            name = getattr(args, 'robot_name', '') or socket.gethostname()[-4:]
            self._s3_name = name
            self._s3 = S3Link(coord, name, self._s3_report, S.S3_LINK_HZ, S.S3_LINK_TIMEOUT_SEC,
                              S.S3_REQUEST_TIMEOUT_SEC, self._safe_log)
            self.get_logger().warn(
                f'SCENARIO 3 -- robot {name}, coordinator {coord}: drives ONLY while the coordinator '
                f'says track; otherwise publishes nothing on {S.CMD_VEL_TOPIC} (Nav2 patrols)')

        self._t_start = time.monotonic()

        from ultralytics import YOLO
        self.get_logger().info('loading VisionAI model (local)')        # 11-10: 로그에 모델 이름·경로 대신 표시 이름
        self._model = YOLO(args.model)
        self._device = args.device
        self._imgsz = args.imgsz

        sensor_qos = QoSProfile(depth=1,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)
        # 2026-10-16 scenario 3: with the server detector the raw image is not needed --
        # the camera's own JPEG feeds the server AND the local fallback, and is the
        # camera watchdog's clock. The raw 1280x720 subscription plus the viewer's own
        # YOLO cut the ZED delivery to ~6 Hz with 1+ s gaps (measured 2026-10-16).
        self._jpeg_only = self._detector in ('remote', 'auto')   # 10-19: single-robot runs too
        self._cam_gap = False
        self._odom_gap = False          # 11-08: scenario 3 odom gap (not terminal)
        self._overlay_pub = None
        self._s3_lock_box = None        # last box of the locked person (re-lock after an id switch)
        self._s3_lock_box_t = None
        if self._jpeg_only:
            self.get_logger().warn(
                f'SCENARIO 3 CAMERA -- JPEG only ({S.REMOTE_IMAGE_TOPIC}); the raw image '
                f'{args.input_topic} is not subscribed')
        else:
            self.create_subscription(Image, args.input_topic, self._on_image,
                                     sensor_qos, callback_group=self._cbg)
            self.get_logger().info(f'subscribing to image topic: {args.input_topic}')
        if self._s3 is not None or self._jpeg_only:
            # boxes for live_view --viewer overlay (it no longer runs its own YOLO)
            self._overlay_pub = self.create_publisher(String, S.S3_OVERLAY_TOPIC, 5)
        self.create_subscription(CameraInfo, S.CAMERA_INFO_TOPIC, self._on_camera_info,
                                 sensor_qos, callback_group=self._cbg)

        self.create_subscription(Odometry, S.ODOM_TOPIC, self._on_odom,
                                 10, callback_group=self._cbg)
        if self._detector in ('remote', 'auto'):
            self.create_subscription(CompressedImage, S.REMOTE_IMAGE_TOPIC, self._on_jpeg,
                                     sensor_qos, callback_group=self._cbg)
            self.get_logger().info(f'subscribing to compressed camera for the server: {S.REMOTE_IMAGE_TOPIC}')

        # /joint_states always: steering velocities gate the odom yaw filter,
        # head yaw corrects the camera bearing when following.
        self.create_subscription(JointState, '/joint_states', self._on_joints,
                                 10, callback_group=self._cbg)
        if self._follow:
            self.create_subscription(LaserScan, S.SCAN_TOPIC, self._on_scan,
                                     sensor_qos, callback_group=self._cbg)
            self.get_logger().info(f'subscribing to lidar: {S.SCAN_TOPIC}')

        # /cmd_vel subscriber (swerve_drive_controller) advertises BEST_EFFORT.
        self._pub = self.create_publisher(
            Twist, S.CMD_VEL_TOPIC,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                       history=HistoryPolicy.KEEP_LAST))

        os.makedirs(args.save_dir, exist_ok=True)
        self._save_dir = args.save_dir

        threading.Thread(target=self._inference_loop, name='yolo-infer',
                         daemon=True).start()
        self._timer = self.create_timer(1.0 / S.CMD_PUBLISH_HZ,
                                        self._control_tick,
                                        callback_group=self._cbg)

    # ------------------------------------------------------------------ input
    def _on_image(self, msg):
        with self._lock:
            self._latest_frame = msg
            self._last_frame_mono = time.monotonic()
            self._frames_in += 1
            self._img_w = min(msg.width, S.WORK_WIDTH)
            if not self._first_frame_seen:
                self._first_frame_seen = True
                self.get_logger().info(
                    f'first camera frame received ({msg.width}x{msg.height}, '
                    f'encoding={msg.encoding}) -> YOLO works at {self._img_w} px wide')

    def _on_camera_info(self, msg):
        fx, cx, w = float(msg.k[0]), float(msg.k[2]), int(msg.width)
        if fx <= 0.0 or w <= 0:
            return
        first = self._cam_info is None
        with self._lock:
            self._cam_info = (fx, cx, w)
        if first:
            wfx, wcx = LF.scale_intrinsics(fx, cx, w, min(w, S.WORK_WIDTH))
            self.get_logger().info(
                f'camera_info {w}x{msg.height}: fx {fx:.2f} cx {cx:.2f} -> at working '
                f'width {min(w, S.WORK_WIDTH)}: fx {wfx:.2f} cx {wcx:.2f}')

    def _on_odom(self, msg):
        y = yaw_from_quat(msg.pose.pose.orientation)
        now = time.monotonic()
        warn = None
        with self._lock:
            self._odom_seen = True
            self._last_odom_mono = now
            self._odom_wz = msg.twist.twist.angular.z
            self._odom_yaw = y
            p = msg.pose.pose.position
            self._odom_xy = (p.x, p.y)
            if self._odom_yaw_start is None:
                self._odom_yaw_start = y
                self._odom_last = y
            else:
                if LF.steering_moving(self._steer_vel, S.STEER_MOVING_RAD_S):
                    # pivots re-aligning: wheels held, odom yaw is an artefact
                    self._odom_skipped_steer += 1
                    self._steer_move_mono = now     # 10-19: scenario 3 reports how long ago (map pose is off then)
                else:
                    d = LF.yaw_delta(self._odom_last, y, S.ODOM_MAX_STEP_RAD)
                    if d == 0.0 and abs(wrap_pi(y - self._odom_last)) > S.ODOM_MAX_STEP_RAD:
                        self._odom_glitches += 1
                    self._odom_accum += d
                self._odom_last = y
            if ((self._odom_glitches or self._odom_skipped_steer)
                    and now - self._odom_warn_t > 2.0):
                self._odom_warn_t = now
                warn = (f'odom yaw filter: dropped {self._odom_glitches} glitch steps, '
                        f'skipped {self._odom_skipped_steer} msgs while steering moved '
                        f'(accum {math.degrees(self._odom_accum):+.1f} deg)')
        if warn:
            self.get_logger().warn(warn)

    def _on_scan(self, msg):
        with self._lock:
            self._latest_scan = msg
            self._last_scan_mono = time.monotonic()
            self._scan_seen = True

    def _on_joints(self, msg):
        names = list(msg.name)
        vels = []
        for j in S.STEER_JOINTS:
            try:
                k = names.index(j)
                vels.append(float(msg.velocity[k]) if k < len(msg.velocity) else 0.0)
            except ValueError:
                vels.append(0.0)
        def pos(j):
            try:
                return float(msg.position[names.index(j)])
            except (ValueError, IndexError):
                return None
        hy, hp, lift = pos('head_joint2'), pos('head_joint1'), pos('lift_joint')
        with self._lock:
            self._steer_vel = vels
            if hy is not None:
                self._head_yaw = hy
            if hp is not None:
                self._head_pitch = hp
            if lift is not None:
                self._lift = lift

    # ------------------------------------------------------ following helpers
    def _bearing_of(self, person):
        """Robot-frame bearing [rad] of a bbox (CCW positive)."""
        x1, _, x2, _ = person[1]
        with self._lock:
            hy, info, w = self._head_yaw, self._cam_info, self._img_w
        if info is not None and w:
            fx, cx = LF.scale_intrinsics(info[0], info[1], info[2], w)
        else:                                   # before the first camera_info
            fx, cx = LF.scale_intrinsics(S.CAM_FX, S.CAM_CX, S.CAM_FALLBACK_WIDTH,
                                         w or S.CAM_FALLBACK_WIDTH)
        return LF.bearing_from_bbox(x1, x2, fx, cx, hy)

    def _update_person_distance(self, person, now):
        """Lidar distance to the locked person, if a fresh scan is available."""
        with self._lock:
            scan, t_scan = self._latest_scan, self._last_scan_mono
        if scan is None or t_scan is None or (now - t_scan) > S.CAM_SCAN_MAX_SKEW_SEC:
            return
        bearing = self._bearing_of(person)
        r_min = max(scan.range_min, S.PROX_MIN_RANGE_VALID)
        d_win = LF.lidar_distance_at(scan.ranges, scan.angle_min, scan.angle_increment,
                                     bearing, S.LIDAR_WINDOW_HALF_RAD, S.LIDAR_PERCENTILE,
                                     r_min, S.FOLLOW_MAX_DIST, S.LIDAR_MIN_VALID_BEAMS)
        d, xy = d_win, None
        if self._dist_method == 'cluster':
            try:
                xy = self._cluster_person(person, scan, r_min, now)
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().error(f'cluster distance failed: {exc!r}',
                                        throttle_duration_sec=5.0)
            if xy is not None:
                d = math.hypot(xy[0], xy[1])
                bearing = math.atan2(xy[1], xy[0])
            self._dist_n['cluster' if xy is not None else 'fallback'] += 1
            if now - self._dist_log_t >= 2.0:
                self._dist_log_t = now
                self.get_logger().info(
                    'DIST cluster=' + (f'{d:.2f}m @ {math.degrees(bearing):+.1f}deg '
                                       f'({xy[2]} obj)' if xy is not None else '---') +
                    ' window=' + (f'{d_win:.2f}m' if d_win is not None else '---') +
                    f' [cluster {self._dist_n["cluster"]} / window-fallback '
                    f'{self._dist_n["fallback"]}]')
        with self._lock:
            self._last_bearing = bearing
            if d is not None:
                self._last_dist, self._last_dist_mono = d, now
                self._s3_locked_xy = (d * math.cos(bearing), d * math.sin(bearing))
                self._s3_locked_t = now

    def _cluster_person(self, person, scan, r_min, now):
        """Senior's method: (x, y, n_obj) of the lidar object under the bbox, or None."""
        with self._lock:
            lock_id = self._lock_id
        prev = None
        if (self._person_xy is not None and self._person_xy_id == lock_id
                and lock_id is not None
                and now - self._person_xy_mono <= S.CLUSTER_PREV_MAX_AGE_SEC):
            prev = self._person_xy
        res = self._cluster_xy(person, scan, r_min, prev)
        if res is not None:
            self._person_xy, self._person_xy_mono = (res[0], res[1]), now
            self._person_xy_id = lock_id
        return res

    def _cluster_xy(self, person, scan, r_min, prev):
        """Stateless cluster association: (x, y, n_obj) or None."""
        x1, _, x2, _ = person[1]
        with self._lock:
            lift, hp, hy = self._lift, self._head_pitch, self._head_yaw
            info, w = self._cam_info, self._img_w
        if info is not None and w:
            fx, cx = LF.scale_intrinsics(info[0], info[1], info[2], w)
        else:
            fx, cx = LF.scale_intrinsics(S.CAM_FX, S.CAM_CX, S.CAM_FALLBACK_WIDTH,
                                         w or S.CAM_FALLBACK_WIDTH)
        R, p = LF.camera_pose(lift, hp, hy, S.URDF_ARM_BASE_XYZ, S.URDF_HEAD1_XYZ,
                              S.URDF_HEAD2_XYZ, S.URDF_CAM_XYZ, S.URDF_OPTICAL_RPY)
        clusters = LF.scan_clusters(scan.ranges, scan.angle_min, scan.angle_increment,
                                    r_min, S.FOLLOW_MAX_DIST, S.CLUSTER_HALF_RAD,
                                    S.CLUSTER_JUMP_ABS, S.CLUSTER_JUMP_REL,
                                    S.CLUSTER_MAX_GAP, S.CLUSTER_MIN_POINTS)
        return LF.associate_person(
            clusters, x1, x2,
            lambda xs, ys: LF.project_u(xs, ys, S.LIDAR_PLANE_Z, R, p, fx, cx),
            prev, S.CLUSTER_MIN_INSIDE, S.CLUSTER_MAX_WIDTH, S.CLUSTER_MARGIN_PX,
            S.CLUSTER_GATE, S.CLUSTER_MERGE_DIST)

    # ------------------------------------------------------ scenario 3
    def _s3_store_persons(self, persons, now):
        """base_link (x, y) of every detection (cluster, else the +-5 deg window)."""
        with self._lock:
            scan, t_scan = self._latest_scan, self._last_scan_mono
        xys = [None] * len(persons)
        if scan is not None and t_scan is not None and now - t_scan <= S.CAM_SCAN_MAX_SKEW_SEC * 2:
            r_min = max(scan.range_min, S.PROX_MIN_RANGE_VALID)
            for i, pr in enumerate(persons):
                try:
                    res = self._cluster_xy(pr, scan, r_min, None)
                    if res is not None:
                        xys[i] = (res[0], res[1])
                        continue
                    b = self._bearing_of(pr)
                    d = LF.lidar_distance_at(scan.ranges, scan.angle_min, scan.angle_increment,
                                             b, S.LIDAR_WINDOW_HALF_RAD, S.LIDAR_PERCENTILE,
                                             r_min, S.FOLLOW_MAX_DIST, S.LIDAR_MIN_VALID_BEAMS)
                    if d is not None:
                        xys[i] = (d * math.cos(b), d * math.sin(b))
                except Exception:                          # noqa: BLE001
                    pass
        with self._lock:
            # 11-09: ByteTrack id 도 함께 (판정 화면 카메라 패널에서 침입자 박스를 빨간색으로)
            self._s3_persons = [(x[0], x[1], pr[0], pr[2]) for x, pr in zip(xys, persons) if x is not None]
            self._s3_persons_t = now
        return xys

    def _s3_report(self):
        now = time.monotonic()
        with self._lock:
            state, lock_id = self._state, self._lock_id
            lxy, lt = self._s3_locked_xy, self._s3_locked_t
            pts, pt = self._s3_persons, self._s3_persons_t
        locked = (state in (STOPPED_CONFIRM, TRACKING, PROX_HOLD, ESCAPE) and lock_id is not None
                  and lxy is not None and lt is not None and now - lt <= S.S3_REPORT_FRESH_SEC)
        fresh = pt is not None and now - pt <= S.S3_REPORT_FRESH_SEC
        with self._lock:
            sm, wz = self._steer_move_mono, self._odom_wz
        return {'state': state,
                # 10-19: the coordinator ignores this robot's map sightings while the pose is unsettled
                'pivot_quiet_s': None if sm is None else round(now - sm, 2),
                'wz': round(float(wz or 0.0), 3),
                'mode_ack': 'passive' if state in (PASSIVE, WAIT_CAMERA, STOPPED) else 'track',
                'stopped': state == STOPPED, 'locked': bool(locked),
                'target_xy': [round(lxy[0], 3), round(lxy[1], 3)] if locked else None,
                'lock_id': lock_id if locked else None,          # 11-09: 판정 화면 침입자(빨간 박스)
                # [x, y, conf, track_id] -- s3_coord 는 q[0], q[1] 만 읽으므로 4번째 값 추가는 호환
                'persons': [[round(q[0], 3), round(q[1], 3), round(q[2], 2), q[3]] for q in pts] if fresh else [],
                'prox_hold': state == PROX_HOLD, 'escape': state == ESCAPE,
                'dry_run': self._dry_run, 'fps': round(self._fps, 1)}

    def _s3_wait_camera(self, now):
        """WAIT_CAMERA in scenario 3: preflight, then PASSIVE -- never the scan sweep."""
        with self._lock:
            seen = self._first_frame_seen
        if not seen:
            return
        if self._preflight is None:
            self._start_preflight()
        if self._preflight == 'running':
            return
        if self._preflight is False and not self._dry_run:
            self.get_logger().error('PREFLIGHT FAILED -- scenario 3 will not drive in --execute',
                                    throttle_duration_sec=5.0)
            return
        if not self._scan_seen or (not self._dry_run and not self._odom_seen):
            self.get_logger().error('scenario 3 waits for /scan and /odom', throttle_duration_sec=5.0)
            return
        with self._lock:
            self._state = PASSIVE
        self.get_logger().warn('SCENARIO 3 READY -- PASSIVE (no /cmd_vel) until the coordinator says track')

    def _s3_search(self):
        """Scenario 3 SCANNING (2026-10-16): no +-80 deg back-and-forth sweep. Each start/reversal of an
        in-place turn re-aligns the swerve pivots, which corrupts the controller odometry that Nav2/AMCL use.
        Turn slowly toward the coordinator's hint (where the person is believed to be) and otherwise hold
        still; the coordinator gives up after track_lost_s / acquire_timeout_s and sends Nav2 instead."""
        with self._lock:
            hint = self._s3_hint
        if hint is not None:
            b = math.atan2(hint[1], hint[0])
            if abs(b) > math.radians(S.S3_SEARCH_DEADBAND_DEG):
                self._publish(math.copysign(S.S3_SEARCH_SPEED, b))
                return
        self._publish(0.0)

    def _s3_odom_gap(self, gap):
        """Scenario 3 (2026-11-08): an /odom gap stops the wheels but does not end the run.

        1116 under CPU load drops /odom for ~0.5 s now and then; the old terminal watchdog ended the
        whole run and the robot stayed 'not connected' until someone restarted it. Same rule as a
        camera gap: zero Twists + PASSIVE, and the coordinator re-assigns track when it is back.
        """
        with self._lock:
            state = self._state
        if not self._odom_gap:
            self._odom_gap = True
            self.get_logger().error(
                f'ODOM GAP: no /odom for {gap:.2f}s (limit {S.ODOM_WATCHDOG_SEC}s) -- '
                f'scenario 3: not driving until /odom returns (run continues)')
        if state not in (PASSIVE, WAIT_CAMERA, STOPPED):
            self._s3_leave_track(f'odom gap {gap:.2f}s')

    def _s3_camera_gap(self, gap):
        """Scenario 3 (2026-10-16): a camera gap stops the wheels but does not end the run.

        Single-robot runs keep the terminal camera watchdog. Here the run lasts until the
        operator ends the scenario, so a gap -> zero Twists + PASSIVE (Nav2/coordinator take
        over); when frames return the coordinator's 'track' re-enters the search as usual.
        """
        with self._lock:
            state = self._state
        if not self._cam_gap:
            self._cam_gap = True
            self.get_logger().error(
                f'CAMERA GAP: no frame for {gap:.2f}s (limit {S.CAMERA_WATCHDOG_SEC}s) -- '
                f'scenario 3: not driving until frames return (run continues)')
        if state not in (PASSIVE, WAIT_CAMERA, STOPPED):
            self._s3_leave_track(f'camera gap {gap:.2f}s')

    def _s3_tick(self, now):
        """Scenario 3 gate, before any motion decision. True = do not drive this tick."""
        mode, hint, link_ok = self._s3.command(now)
        with self._lock:
            state = self._state
            self._s3_hint = (tuple(hint) if hint else None) if mode == 'track' else None
        if state == STOPPED:
            return True
        if state == WAIT_CAMERA:
            self._s3_wait_camera(now)
            return True
        if mode == 'track':
            if state == PASSIVE:
                self._s3_enter_track()
            return False
        if state != PASSIVE:
            self._s3_leave_track(f'coordinator says {mode}' if link_ok else 'coordinator link lost')
        return True

    def _s3_enter_track(self):
        new_ref = self._best_accum()
        with self._lock:
            self._scan_ref = new_ref
            self._wp_index = 0
            self._target = 0.0
            self._stop_emitted = False
            self._stop_reason = None
            self._consecutive = 0
            self._detection_report = None
            self._lock_id = None
            self._err_hist.clear()
            self._last_err = None
            self._track_w = 0.0
            self._track_at = None
            self._confirm_at = None
            self._follow_v = 0.0
            self._last_dist = None
            self._last_dist_mono = None
            self._last_person_mono = None
            self._person_xy = None
            self._prox_state_before = None
            self._prox_hold_since = None
            self._esc = None
            hint = self._s3_hint
            self._state = SCANNING
        self.get_logger().warn(
            f'SCENARIO 3: coordinator says TRACK -- searching '
            + (f'near ({hint[0]:+.2f}, {hint[1]:+.2f}) m (turn toward it once, no sweep)' if hint
               else '(leftmost person, holding still -- no sweep)'))

    def _s3_leave_track(self, why):
        with self._lock:
            was = self._state
            self._state = PASSIVE
            self._esc = None
            self._lock_id = None
            self._consecutive = 0
            self._err_hist.clear()
            self._last_err = None
            self._track_w = 0.0
            self._follow_v = 0.0
            self._last_cmd_w = 0.0
            self._last_cmd_v = 0.0
            self._last_dist = None
            self._last_dist_mono = None
            self._s3_locked_xy = None
            self._prox_state_before = None
            self._prox_hold_since = None
        if not self._dry_run:
            stop = S.make_stop_twist()
            for _ in range(S.S3_ZERO_BURST):
                self._pub.publish(stop)
        self.get_logger().warn(f'SCENARIO 3: {why} -- stop driving (was {was}), PASSIVE')

    def _follow_command(self, now):
        """linear.x for this tick: stale/out-of-range -> decays to 0."""
        with self._lock:
            d, t_d, t_p, hy = (self._last_dist, self._last_dist_mono,
                               self._last_person_mono, self._head_yaw)
        stale = (d is None or t_d is None or (now - t_d) > S.FOLLOW_DIST_STALE_SEC
                 or t_p is None or (now - t_p) > S.FOLLOW_DETECTION_STALE_SEC
                 or abs(hy) > S.HEAD_YAW_MAX_FOR_FOLLOW_RAD)
        v = LF.follow_speed(None if stale else d, self._follow_v,
                            self._target_dist, S.FOLLOW_DIST_DEADBAND, self._kv,
                            S.FOLLOW_MAX_LINEAR_SPEED, S.FOLLOW_SLEW_PER_TICK,
                            S.PROX_STOP_DIST, S.FOLLOW_MAX_DIST)
        v = S.clamp_follow_speed(v)
        self._follow_v = v
        return v, (None if stale else d)

    def _proximity_tick(self, now):
        """Phase 2 guard, runs BEFORE any motion decision. True = must hold."""
        with self._lock:
            scan = self._latest_scan
        if scan is None:
            return self._prox.latched
        # 10-19: turning in place only -> only a near-touch stops it
        rotating = (self._state in (SCANNING, WAIT_CAMERA)
                    or (self._state == PROX_HOLD
                        and self._prox_state_before in (SCANNING, WAIT_CAMERA)))
        stop_d = S.ROTATE_PROX_STOP_DIST if rotating else S.PROX_STOP_DIST
        release_d = S.ROTATE_PROX_RELEASE_DIST if rotating else S.PROX_RELEASE_DIST
        blocked, dmin, amin = LF.proximity_check(
            scan.ranges, scan.angle_min, scan.angle_increment,
            S.PROX_SECTOR_HALF_RAD, stop_d, S.PROX_MIN_BEAMS,
            max(scan.range_min, S.PROX_MIN_RANGE_VALID), S.PROX_SELF_HIT_MASKS_RAD)
        self._prox_min, self._prox_angle = dmin, amin
        return self._prox.update(blocked, dmin, now, release_d)

    def _on_jpeg(self, msg):
        with self._lock:
            self._latest_jpeg = msg
            self._last_jpeg_mono = time.monotonic()
            if not self._jpeg_only:
                return
            self._last_frame_mono = self._last_jpeg_mono
            self._frames_in += 1
            first = not self._first_frame_seen
            self._first_frame_seen = True
            if self._img_w is None and self._cam_info is not None:
                self._img_w = min(self._cam_info[2], S.WORK_WIDTH)
        if first:
            self.get_logger().info(f'first camera JPEG received ({len(msg.data)} bytes, '
                                   f'format={msg.format})')

    # ------------------------------------------------------ remote detector
    def _remote_detect(self, jpeg_msg, now, seq=None):
        """POST one JPEG to the server; returns (persons, seq) or None on failure.

        Same contract as the GR00T bridge: the robot is the HTTP client, the
        server never connects to us. Called from several pool threads at once
        (pipelining), so shared counters are updated under _detect_lock.
        """
        if seq is None:
            with self._detect_lock:
                self._remote_seq += 1
                seq = self._remote_seq
        data = bytes(jpeg_msg.data)
        t0 = time.monotonic()
        try:
            info = self._cam_info
            if info is None or info[2] > S.WORK_WIDTH:     # 1116 HD720 -> working width
                data = shrink_jpeg(data, S.WORK_WIDTH, S.REMOTE_JPEG_QUALITY)
            r = self._http.post(f'{self._server}/detect', data=data,
                                headers={'Content-Type': 'image/jpeg',
                                         'X-Client-Stamp': f'{t0:.6f}',
                                         'X-Seq': str(seq),
                                         'X-Session': self._session},
                                timeout=S.REMOTE_TIMEOUT_SEC)
            r.raise_for_status()
            body = r.json()
            if body.get('stale'):
                with self._detect_lock:
                    self._remote_stale += 1
                return ([], seq, True)
            persons, (w, h) = RD.parse_detections(body)
        except Exception as exc:                           # noqa: BLE001
            with self._detect_lock:
                self._remote_err += 1
                self._remote_last_err = repr(exc)[:120]
                self._failover.remote_failed(time.monotonic())
            return None
        rtt = (time.monotonic() - t0) * 1000.0
        with self._detect_lock:
            self._remote_ok += 1
            self._remote_bytes += len(data)
            self._remote_rtt_ms = rtt
            self._remote_infer_ms = body.get('infer_ms')
            mm = (body.get('speed') or {}).get('inference')      # 11-15 OFL: 서버 신경망 추론만
            if mm is not None and seq is not None:
                self._ofl_model_ms[seq] = float(mm)
                if len(self._ofl_model_ms) > 64:
                    self._ofl_model_ms.pop(next(iter(self._ofl_model_ms)))
            self._failover.remote_ok(time.monotonic())
        with self._lock:
            self._img_w = w
        return (persons, seq, False)

    def _remote_job(self, jpeg_msg, seq):
        """Pool thread: send one frame, apply the result if it is still the newest."""
        try:
            t_cyc = time.perf_counter()                 # 11-15 OFL: 1 Cycle 시작 (보내기 직전)
            res = self._remote_detect(jpeg_msg, time.monotonic(), seq)
            if res is None:
                if self._detector == 'auto' and self._failover.mode(time.monotonic()) == 'local':
                    self.get_logger().error(
                        f'REMOTE DETECTOR DOWN ({self._remote_last_err}) -- '
                        f'FALLING BACK TO LOCAL VisionAI (switch #{self._failover.switch_count})',
                        throttle_duration_sec=2.0)
                return
            persons, rseq, stale = res
            if stale:
                return
            with self._detect_lock:
                if not self._order.accept(rseq):
                    self._ofl_model_ms.pop(rseq, None)
                    return                              # an older frame finished late
                self._handle_detection(persons, None, None)
                self._ofl_cycle.append((time.perf_counter() - t_cyc) * 1000.0)   # 11-15 OFL: Action 까지
                mm = self._ofl_model_ms.pop(rseq, None)
                if mm is not None:
                    self._ofl_infer.append(mm)
        except Exception as exc:                           # noqa: BLE001
            self.get_logger().error(f'remote job failed: {exc!r}')
        finally:
            with self._detect_lock:
                self._budget.release()

    def _detector_mode(self, now):
        if self._detector == 'local':
            return 'local'
        if self._detector == 'remote':
            return 'remote'
        return self._failover.mode(now)

    # -------------------------------------------------------------- inference
    def _ofl_gpu_tick(self, mode, now_m):
        """11-15 OFL: 측정 표시 파일이 있고 온디바이스로 인식 중일 때만 GPU 기록. 이 스레드(추론)에서만 켜고 끈다."""
        if self._gpu_meter is None:
            return
        if now_m - self._gpu_flag_t >= 0.5:
            self._gpu_flag_t = now_m
            self._gpu_flag_on = any(os.path.exists(p) for p in OFL_GPU_FLAGS)
        want = self._gpu_flag_on and mode == 'local'
        try:
            if want and not self._gpu_meter.running:
                if self._gpu_meter.start():
                    self.get_logger().info('OFL GPU METER START (on-device)')
            elif not want and self._gpu_meter.running:
                self.get_logger().info('OFL GPU METER ' + json.dumps(self._gpu_meter.stop()))
            elif want:
                self._gpu_meter.tick()                 # 표본 켜기/끄기 (3 s 마다 1 s, 끌 때 약 0.2 s)
        except Exception as exc:                           # noqa: BLE001  기록 실패가 추적을 막으면 안 됨
            self.get_logger().warn(f'OFL GPU METER error: {exc!r}', throttle_duration_sec=10.0)
            self._gpu_meter = None

    def _inference_loop(self):
        while self._running:
            now_m = time.monotonic()
            mode = self._detector_mode(now_m)
            self._ofl_gpu_tick(mode, now_m)

            # ---- remote path: forward the camera's own JPEG, no re-encode ----
            # Pipelined: up to REMOTE_INFLIGHT requests overlap, so throughput
            # is no longer bounded by one round trip (~80 ms -> ~12 FPS).
            if mode == 'remote':
                with self._lock:
                    jmsg = self._latest_jpeg
                    self._latest_jpeg = None
                    self._latest_frame = None            # local frames are not needed
                if jmsg is None or (now_m - self._last_remote_send) < 1.0 / self._remote_hz:
                    time.sleep(0.002)
                    continue
                with self._detect_lock:
                    if not self._budget.try_acquire():
                        slot = False
                    else:
                        slot = True
                        self._remote_seq += 1
                        seq = self._remote_seq
                if not slot:
                    time.sleep(0.002)                    # all slots busy: skip this frame
                    continue
                self._last_remote_send = now_m
                self._pool.submit(self._remote_job, jmsg, seq)
                # progress log: count completed results (ok counter), not submissions
                if self._infer_t0 is None:
                    self._infer_t0, self._ok_at_t0 = now_m, self._remote_ok
                elif now_m - self._infer_t0 >= 2.0:
                    done = self._remote_ok - self._ok_at_t0
                    self._fps = done / (now_m - self._infer_t0)
                    with self._detect_lock:                      # 11-15 OFL: 이 2 s 창의 p50
                        cyc, inf = self._ofl_cycle, self._ofl_infer
                        self._ofl_cycle, self._ofl_infer = [], []
                    self.get_logger().info(
                        f'REMOTE {self._fps:.1f} FPS rtt={self._remote_rtt_ms or 0:.0f}ms '
                        f'infer={self._remote_infer_ms}ms inflight={self._budget.inflight} '
                        f'ok={self._remote_ok} err={self._remote_err} stale={self._remote_stale} '
                        f'dropped={self._order.dropped} sent={self._remote_bytes/1e6:.1f}MB '
                        f'ofl_cycle_p50={_p50(cyc) or 0:.1f}ms ofl_infer_p50={_p50(inf) or 0:.2f}ms ofl_n={len(cyc)}')
                    self._infer_t0, self._ok_at_t0 = now_m, self._remote_ok
                continue

            # ---- local path (phase 1/2) -------------------------------------
            if self._detector == 'auto' and self._http is not None \
                    and now_m - self._remote_probe_t >= S.REMOTE_PROBE_SEC:
                # while local, probe the server so Failover can bring us back
                self._remote_probe_t = now_m
                with self._lock:
                    jmsg = self._latest_jpeg
                if jmsg is not None:
                    before = self._failover.mode(now_m)
                    self._remote_detect(jmsg, now_m)      # probe only; result not applied
                    if before == 'local' and self._failover.mode(now_m) == 'remote':
                        self._order = RD.ResultOrder()    # fresh sequence after an outage
                        self.get_logger().warn(
                            f'REMOTE DETECTOR BACK -- switching to server VisionAI '
                            f'(switch #{self._failover.switch_count})')
            with self._lock:
                if self._jpeg_only:
                    msg, self._latest_jpeg = self._latest_jpeg, None
                else:
                    msg, self._latest_frame = self._latest_frame, None
            if msg is None:
                time.sleep(0.005)
                continue
            t_cyc = time.perf_counter()                 # 11-15 OFL: 1 Cycle 시작 (입력)
            try:
                if self._jpeg_only:
                    import cv2
                    import numpy as np
                    img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
                    if img is None:
                        raise ValueError('JPEG decode failed')
                    frame = downscale_to_width(img, S.WORK_WIDTH)
                    with self._lock:
                        self._img_w = frame.shape[1]
                else:
                    frame = downscale_to_width(imgmsg_to_bgr(msg), S.WORK_WIDTH)
                # track() rather than predict(): we must keep the SAME person
                # across frames, otherwise the robot would swing between people.
                # conf=TRACKER_INPUT_CONF, NOT CONF_THRESHOLD: ByteTrack needs
                # the weak boxes to associate across frames. Passing 0.5 here
                # starved it and it minted a new id every time the box wobbled.
                # GOAL.md's "conf >= 0.5" is applied below, to the output.
                res = self._model.track(
                    frame, persist=True, tracker=S.TRACKER_CFG,
                    imgsz=self._imgsz, conf=S.TRACKER_INPUT_CONF,
                    classes=[S.PERSON_CLASS_ID], device=self._device,
                    verbose=False)[0]
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().error(f'inference failed: {exc}')
                continue

            persons = []
            for b in res.boxes:
                if int(b.cls.item()) != S.PERSON_CLASS_ID:
                    continue
                conf = float(b.conf.item())
                if conf < S.CONF_THRESHOLD:
                    continue
                tid = int(b.id.item()) if b.id is not None else None
                persons.append((conf, [round(v, 1) for v in b.xyxy[0].tolist()],
                                tid))

            self._infer_count += 1
            now = time.monotonic()
            if self._infer_t0 is None:
                self._infer_t0 = now
            elif now - self._infer_t0 >= 2.0:
                self._fps = self._infer_count / (now - self._infer_t0)
                with self._detect_lock:                          # 11-15 OFL: 이 2 s 창의 p50
                    cyc, inf = self._ofl_cycle, self._ofl_infer
                    self._ofl_cycle, self._ofl_infer = [], []
                self.get_logger().info(
                    f'VisionAI {self._fps:.1f} FPS (frames_in={self._frames_in}) '
                    f'ofl_cycle_p50={_p50(cyc) or 0:.1f}ms ofl_infer_p50={_p50(inf) or 0:.2f}ms ofl_n={len(cyc)}')
                self._infer_count, self._infer_t0 = 0, now

            with self._detect_lock:
                self._handle_detection(persons, res, frame)
                self._ofl_cycle.append((time.perf_counter() - t_cyc) * 1000.0)   # 11-15 OFL: Action 까지
                sp = getattr(res, 'speed', None) or {}
                if sp.get('inference') is not None:
                    self._ofl_infer.append(float(sp['inference']))

    # ------------------------------------------------------------- tracking
    def _find_locked(self, persons, lock_id):
        """The person we committed to, or None if that id is not in frame.

        Deliberately does NOT fall back to another person: switching targets
        mid-track would make the robot swing between people. If the locked id
        is gone we wait it out and go back to scanning instead.
        """
        if lock_id is None:
            return LF.select_person(persons)
        for pr in persons:
            if pr[2] == lock_id:
                if self._s3 is not None:
                    self._s3_lock_box, self._s3_lock_box_t = list(pr[1]), time.monotonic()
                return pr
        if self._s3 is not None:
            return self._s3_relock(persons, lock_id)
        return None

    def _s3_relock(self, persons, lock_id):
        """Scenario 3: same place, new tracker id -> keep following (never jump to another person)."""
        box, t = self._s3_lock_box, self._s3_lock_box_t
        if box is None or t is None or time.monotonic() - t > S.S3_RELOCK_SEC:
            return None
        k = LF.relock_candidate(persons, box, self._img_w, S.S3_RELOCK_IOU, S.S3_RELOCK_CENTER_FRAC)
        if k is None or persons[k][2] is None:
            return None
        pr = persons[k]
        with self._lock:
            self._lock_id = pr[2]
        self._s3_lock_box, self._s3_lock_box_t = list(pr[1]), time.monotonic()
        self.get_logger().warn(f'SCENARIO 3 RE-LOCK: tracker id {lock_id} -> {pr[2]} at the same place '
                               f'(conf {pr[0]:.2f}) -- same person, keep following')
        return pr

    def _err_of(self, person):
        """Normalised horizontal error of a bbox centre: -1 (left) .. +1 (right)."""
        w = self._img_w
        if not w:
            return None
        x1, _, x2, _ = person[1]
        cx = (x1 + x2) / 2.0
        return (cx - w / 2.0) / (w / 2.0)

    def _publish_overlay(self, persons, state, lock_id):
        """Scenario 3: what base_scanner saw, for live_view --viewer overlay (display only)."""
        if self._overlay_pub is None:
            return
        try:
            with self._lock:
                w, d, td = self._img_w, self._last_dist, self._last_dist_mono
            fresh = d is not None and td is not None and time.monotonic() - td <= 0.5
            m = String()
            m.data = json.dumps({
                'w': w, 'state': state, 'lock': lock_id,
                'coord': (self._s3.command(time.monotonic())[0] if self._s3 is not None else None),
                'dist': round(d, 3) if fresh else None, 'fps': round(self._fps, 1),
                'persons': [[round(float(v), 1) for v in pr[1]] + [round(pr[0], 2), pr[2]]
                            for pr in persons]})
            self._overlay_pub.publish(m)
        except Exception:                                  # noqa: BLE001
            pass                                           # display only -- never disturb control

    def _handle_detection(self, persons, res, frame):
        now = time.monotonic()
        with self._lock:
            state = self._state
            lock_id = self._lock_id
        self._publish_overlay(persons, state, lock_id)

        if state == STOPPED:
            return
        if state == PASSIVE:                      # scenario 3: only report what we see
            self._s3_store_persons(persons, now)
            return
        # 10-19 (operator): a NEW person may be confirmed during a proximity hold
        # or an escape too (before, detections were dropped there and the robot
        # never saw the person while it was busy with walls). The detection
        # thread only records it; the control tick ends the escape (_pending_person).
        in_hold = state in (PROX_HOLD, ESCAPE) and lock_id is None

        # Once locked, only the locked person counts -- for presence and for
        # the control error alike.
        if state in (STOPPED_CONFIRM, TRACKING, PROX_HOLD, ESCAPE):
            target = self._find_locked(persons, lock_id)
            if target is None:
                return
            err = self._err_of(target)
            with self._lock:
                self._last_person_mono = now
                if err is not None:
                    self._err_hist.append(err)
                    self._last_err = sum(self._err_hist) / len(self._err_hist)
            if self._follow:
                self._update_person_distance(target, now)
            return

        # --- SCANNING / WAIT_CAMERA: look for a new person to commit to ---
        xys = self._s3_store_persons(persons, now) if self._s3 is not None else None
        with self._lock:
            hint = self._s3_hint
        if hint is not None and persons:
            # scenario 3 handover: only the person near where we were told to look
            k = LF.nearest_to_hint(xys or [], hint, S.S3_HINT_GATE)
            persons = [] if k is None else [persons[k]]
        with self._lock:
            if persons:
                self._last_person_mono = now
            if not persons:
                if self._consecutive:
                    self.get_logger().info(
                        f'no person -- streak reset ({self._consecutive} -> 0)')
                self._consecutive = 0
                self._err_hist.clear()
                self._last_err = None
                return
            self._consecutive += 1
            # operator 2026-09-30: with several people, take the LEFTMOST one
            best = LF.select_person(persons)
            self.get_logger().info(
                f'DETECT person x{len(persons)} leftmost conf={best[0]:.2f} '
                f'id={best[2]} cx={(best[1][0] + best[1][2]) / 2:.0f} '
                f'streak={self._consecutive}/{S.CONSECUTIVE_HITS_TO_STOP}')
            reached = self._consecutive >= S.CONSECUTIVE_HITS_TO_STOP

        if reached:
            err = self._err_of(best)
            if self._s3 is not None:
                self._s3_lock_box, self._s3_lock_box_t = list(best[1]), time.monotonic()
            with self._lock:
                self._lock_id = best[2]
                self._err_hist.clear()
                if err is not None:
                    self._err_hist.append(err)
                self._last_err = err
            shot = self._save_shot(res, frame)
            self._detection_report = {
                'persons': persons, 'screenshot': shot,
                'lock_id': best[2],
                'heading_deg': math.degrees(self._best_accum()),
                'time': datetime.now().isoformat(timespec='seconds'),
            }
            self.get_logger().info('*' * 72)
            self.get_logger().info(
                f'PERSON CONFIRMED after {S.CONSECUTIVE_HITS_TO_STOP} '
                f'consecutive frames -- STOPPING BASE NOW')
            for conf, box, tid in persons:
                self.get_logger().info(f'    conf={conf:.3f} id={tid} xyxy={box}')
            self.get_logger().info(
                f'    locked onto track id={best[2]}, '
                f'err={err if err is None else round(err, 3)}')
            self.get_logger().info(
                f'    heading at stop: {math.degrees(self._best_accum()):+.2f} deg')
            self.get_logger().info(f'    screenshot: {shot}')
            self.get_logger().info('*' * 72)
            if in_hold:
                self._pending_person = True      # control tick stops the escape/hold
            else:
                self._stop('person detected', resumable=True)

    def _save_shot(self, res, frame):
        if res is None or frame is None:
            return None            # remote detector: no local frame to draw on
        try:
            import cv2
            ts = datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(self._save_dir, f'base_detection_{ts}.jpg')
            cv2.imwrite(path, res.plot())
            cv2.imwrite(path.replace('.jpg', '_raw.jpg'), frame)
            return path
        except Exception as exc:                           # noqa: BLE001
            self.get_logger().error(f'could not save screenshot: {exc}')
            return None

    # --------------------------------------------------------------- preflight
    def _start_preflight(self):
        """Ask controller_manager whether the base is actually usable.

        ffw_sg2_base has died twice mid-session, and when it dies the
        swerve command interfaces silently become unavailable -- publishing
        Twist then does nothing while we believe we are turning. So we verify
        BOTH the hardware component and the controller are active before we
        are allowed to move.
        """
        self._preflight = 'running'
        if not _CM_SRV:
            self.get_logger().error(
                'controller_manager_msgs unavailable -- cannot run preflight')
            self._preflight = False
            return

        self._cli_hw = self.create_client(
            ListHardwareComponents, '/controller_manager/list_hardware_components',
            callback_group=self._cbg)
        self._cli_ctrl = self.create_client(
            ListControllers, '/controller_manager/list_controllers',
            callback_group=self._cbg)

        for cli, name in ((self._cli_hw, 'list_hardware_components'),
                          (self._cli_ctrl, 'list_controllers')):
            if not cli.wait_for_service(timeout_sec=5.0):
                self.get_logger().error(
                    f'PREFLIGHT: /controller_manager/{name} unavailable')
                self._preflight = False
                return

        self._cli_hw.call_async(ListHardwareComponents.Request()) \
            .add_done_callback(self._on_pf_hw)
        self._cli_ctrl.call_async(ListControllers.Request()) \
            .add_done_callback(self._on_pf_ctrl)

    def _on_pf_hw(self, fut):
        try:
            comps = fut.result().component
        except Exception as exc:                           # noqa: BLE001
            self.get_logger().error(f'PREFLIGHT hw query failed: {exc}')
            self._pf_hw = False
            return self._finish_preflight()
        ok = True
        for want in S.REQUIRED_HARDWARE_COMPONENTS:
            state = next((c.state.label for c in comps if c.name == want),
                         '<missing>')
            good = (state == 'active')
            ok = ok and good
            self.get_logger().info(
                f'PREFLIGHT hardware {want}: {state} '
                f'-> {"OK" if good else "FAIL"}')
        self._pf_hw = ok
        self._finish_preflight()

    def _on_pf_ctrl(self, fut):
        try:
            ctrls = fut.result().controller
        except Exception as exc:                           # noqa: BLE001
            self.get_logger().error(f'PREFLIGHT ctrl query failed: {exc}')
            self._pf_ctrl = False
            return self._finish_preflight()
        state = next((c.state for c in ctrls
                      if c.name == S.REQUIRED_CONTROLLER), '<missing>')
        self._pf_ctrl = (state == 'active')
        self.get_logger().info(
            f'PREFLIGHT controller {S.REQUIRED_CONTROLLER}: {state} '
            f'-> {"OK" if self._pf_ctrl else "FAIL"}')
        self._finish_preflight()

    def _finish_preflight(self):
        if self._pf_hw is None or self._pf_ctrl is None:
            return
        self._preflight = bool(self._pf_hw and self._pf_ctrl)
        if self._preflight:
            self.get_logger().info('PREFLIGHT PASSED')
        else:
            self.get_logger().error(
                'PREFLIGHT FAILED -- the base is not in a usable state. '
                'Refusing to move.')

    # ---------------------------------------------------------------- heading
    def _scan_heading(self):
        """Heading relative to the current scan reference.

        Scanning and its +-90 limit work in this frame. The reference is
        re-zeroed wherever the robot ends up when it loses a tracked person,
        so a scan always sweeps around where it is now, not around where the
        run happened to start.
        """
        return self._best_accum() - self._scan_ref

    def _best_accum(self):
        """Most conservative accumulated-rotation estimate.

        odom is truth when available; the open-loop integral of what we
        commanded is the cross-check. Taking the larger magnitude means a
        failure of either estimator can only make us stop EARLIER.
        """
        with self._lock:
            odom_v = self._odom_accum if self._odom_seen else 0.0
            ol_v = self._openloop_accum
        # Return the larger-magnitude estimate WITH ITS OWN SIGN.
        # An earlier version took the magnitude from one estimator and the sign
        # from odom; while stationary odom is ~1e-5 of either sign, so the
        # reported heading could flip sign against the direction we were
        # actually commanding, and the scan would never converge on a waypoint.
        return odom_v if abs(odom_v) >= abs(ol_v) else ol_v

    # ------------------------------------------------------------ fault/resume
    def _fault(self, reason):
        """A fault stop that can never be resumed from.

        While HOLDING a stop has already been emitted, so plain _stop() would
        return early and leave the state resumable. A camera or odom failure
        must not be forgotten just because we happened to be holding for a
        person at the time.
        """
        with self._lock:
            holding = (self._state == HOLDING)
            if holding:
                self._state = STOPPED
                self._stop_reason = reason
        if holding:
            self._safe_log(
                'error', f'FAULT while holding ({reason}) -- now TERMINAL, '
                         f'will NOT resume')
            return
        self._stop(reason)

    def _begin_tracking(self, now):
        """Prove the stop, then start tracking.

        The requirement is 'it stops when it sees a person'. Tracking must not
        blur that, so we hold a full stop for STOP_CONFIRM_SEC and log the
        measured odom angular velocity as evidence before commanding anything.
        """
        with self._lock:
            held = now - (self._confirm_at or now)
            wz = self._odom_wz
            lock_id = self._lock_id
            self._stop_emitted = False      # allow publishing again
            self._stop_reason = None
            self._state = TRACKING
            self._track_at = now
            self._track_w = 0.0
        self.get_logger().info('=' * 72)
        self.get_logger().info(
            f'STOP CONFIRMED -- held {held:.2f}s, measured odom |angular.z| = '
            f'{abs(wz):.4f} rad/s')
        self.get_logger().info(
            f'BEGIN TRACKING -- locked id={lock_id}, Kp={self._kp:.2f}, '
            f'sign={S.TRACK_SIGN:+.0f}, deadband={S.TRACK_DEADBAND:.2f}, '
            f'max {S.TRACK_MAX_ANGULAR_SPEED:.2f} rad/s')
        self.get_logger().info('=' * 72)

    def _track_command(self):
        """Tracking correction: deadband -> P -> clamp -> slew limit."""
        with self._lock:
            err = self._last_err
        if err is None:
            return 0.0, None
        desired = 0.0 if abs(err) < S.TRACK_DEADBAND \
            else S.TRACK_SIGN * self._kp * err
        desired = S.clamp_track_speed(desired)
        # Slew limit so a jumpy detection cannot make the robot snap round.
        delta = desired - self._track_w
        if delta > S.TRACK_SLEW_PER_TICK:
            desired = self._track_w + S.TRACK_SLEW_PER_TICK
        elif delta < -S.TRACK_SLEW_PER_TICK:
            desired = self._track_w - S.TRACK_SLEW_PER_TICK
        self._track_w = desired
        return desired, err

    DJ_RAIL_KP = 1.0                 # angular.z per rad of face error
    DJ_RAIL_DEADBAND = math.radians(3.0)
    DJ_RAIL_FACE_DEG = 15.0          # forward only within this of the face direction

    def _dj_rail_w(self):
        """DJ 2026-11-27: (angular.z, aligned) to turn toward the coordinator's rail_face, or None (no rail rule).
        rail_face comes with every reply (5 Hz); the robot's own turning since that reply is taken off
        (odom heading, + = left, same as angular.z)."""
        if self._s3 is None:
            return None
        rf = self._s3.rail_face()
        if rf is None:
            self._dj_rail_ref = None
            return None
        face, seq = rf
        with self._lock:
            acc = self._odom_accum if self._odom_seen else self._openloop_accum
        ref = getattr(self, '_dj_rail_ref', None)
        if ref is None or ref[0] != seq:
            ref = self._dj_rail_ref = (seq, face, acc)
        f = ref[1] - (acc - ref[2])
        f = math.atan2(math.sin(f), math.cos(f))
        desired = 0.0 if abs(f) < self.DJ_RAIL_DEADBAND else S.clamp_track_speed(self.DJ_RAIL_KP * f)
        delta = desired - self._track_w                       # same slew limit as person tracking
        if delta > S.TRACK_SLEW_PER_TICK:
            desired = self._track_w + S.TRACK_SLEW_PER_TICK
        elif delta < -S.TRACK_SLEW_PER_TICK:
            desired = self._track_w - S.TRACK_SLEW_PER_TICK
        self._track_w = desired
        return desired, abs(f) <= math.radians(self.DJ_RAIL_FACE_DEG)

    def _resume(self, clear_for):
        # Re-zero here: scanning restarts around wherever losing the person
        # left us, not around the original heading.
        new_ref = self._best_accum()
        with self._lock:
            self._scan_ref = new_ref
            self._wp_index = 0
            self._target = 0.0
        with self._lock:
            self._stop_emitted = False
            self._stop_reason = None
            self._consecutive = 0
            self._detection_report = None
            self._lock_id = None
            self._err_hist.clear()
            self._last_err = None
            self._track_w = 0.0
            self._track_at = None
            self._confirm_at = None
            self._follow_v = 0.0
            self._last_dist = None
            self._last_dist_mono = None
            self._state = SCANNING
        self.get_logger().info('=' * 72)
        self.get_logger().info(
            f'PERSON CLEAR for {clear_for:.1f}s -- RESUMING SCAN. '
            f'scan reference re-zeroed at absolute '
            f'{math.degrees(new_ref):+.2f} deg; will sweep '
            f'+-{S.SCAN_AMPLITUDE_DEG:.0f} deg around it')
        self.get_logger().info('=' * 72)

    # ---------------------------------------------------------------- control
    def _control_tick(self):
        # The timer is in a ReentrantCallbackGroup: a slow tick (escape start) let the next
        # tick run concurrently and see a half-built escape. Skip a tick instead of overlapping.
        if not self._tick_lock.acquire(blocking=False):
            return
        try:
            self._control_tick_body()
        finally:
            self._tick_lock.release()

    def _control_tick_body(self):
        now = time.monotonic()
        dt = 0.0 if self._last_tick is None else now - self._last_tick
        self._last_tick = now

        # open-loop integration of whatever we last commanded
        with self._lock:
            self._openloop_accum += self._last_cmd_w * dt
            self._openloop_dist += abs(self._last_cmd_v) * dt

        # ABSOLUTE_TIMEOUT_SEC is None when the operator disabled the time
        # bound; in that case the run ends only via a watchdog, the person
        # hold, or a signal.
        if (S.ABSOLUTE_TIMEOUT_SEC
                and now - self._t_start >= S.ABSOLUTE_TIMEOUT_SEC):
            if self._state != STOPPED:
                self.get_logger().error(
                    f'ABSOLUTE TIMEOUT {S.ABSOLUTE_TIMEOUT_SEC:.0f}s -- stopping')
                self._stop('absolute timeout')
            self._running = False
            raise SystemExit(0)

        if self._state == STOPPED:
            return

        with self._lock:
            seen, last = self._first_frame_seen, self._last_frame_mono
            odom_seen, odom_last = self._odom_seen, self._last_odom_mono
        if seen and last is not None and (now - last) > S.CAMERA_WATCHDOG_SEC:
            if self._s3 is not None:
                self._s3_camera_gap(now - last)
                return
            self.get_logger().error(
                f'CAMERA WATCHDOG: no frame for {now - last:.2f}s '
                f'(limit {S.CAMERA_WATCHDOG_SEC}s) -- stopping')
            self._fault('camera watchdog')
            return
        if self._cam_gap:
            self._cam_gap = False
            self.get_logger().warn('CAMERA BACK -- scenario 3 continues (the coordinator decides '
                                   'whether to track again)')

        if self._odom_gap:
            self._odom_gap = False
            self.get_logger().warn('ODOM BACK -- scenario 3 continues (the coordinator decides '
                                   'whether to track again)')

        # Odom watchdog: armed only once odom has been seen, so a run that
        # never had odom is handled by the preflight/execute gate instead.
        if (odom_seen and odom_last is not None
                and (now - odom_last) > S.ODOM_WATCHDOG_SEC):
            if self._s3 is not None:                  # 11-08: scenario 3 -> stop the wheels, wait, keep running
                self._s3_odom_gap(now - odom_last)
                return
            self.get_logger().error(
                f'ODOM WATCHDOG: no /odom for {now - odom_last:.2f}s '
                f'(limit {S.ODOM_WATCHDOG_SEC}s) -- rotation feedback lost, '
                f'stopping')
            self._fault('odom watchdog')
            return

        # ---- phase 2: lidar watchdog + PROXIMITY STOP (before any motion) ----
        if self._follow:
            with self._lock:
                scan_seen, scan_last = self._scan_seen, self._last_scan_mono
            if scan_seen and scan_last is not None and (now - scan_last) > S.SCAN_WATCHDOG_SEC:
                self.get_logger().error(
                    f'SCAN WATCHDOG: no /scan for {now - scan_last:.2f}s '
                    f'(limit {S.SCAN_WATCHDOG_SEC}s) -- proximity guard blind, stopping')
                self._fault('scan watchdog')
                return
            if self._s3 is not None and self._s3_tick(now):
                return
            if self._pending_person:
                self._pending_person = False
                if self._esc is not None:
                    self._esc = None
                    self.get_logger().warn('PERSON CONFIRMED during the escape -- escape ended')
                self._prox_state_before = None
                self._prox_hold_since = None
                with self._lock:
                    self._stop_emitted = False
                self._stop('person detected', resumable=True)
                return
            if self._state == ESCAPE:
                self._escape_tick(now)
                return
            hold = self._proximity_tick(now)
            if hold:
                if self._state != PROX_HOLD and self._state != STOPPED:
                    self._prox_state_before = self._state
                    self.get_logger().warn(
                        f'PROXIMITY STOP: {self._prox_min:.2f} m at '
                        f'{math.degrees(self._prox_angle):+.0f} deg < {S.PROX_STOP_DIST:.2f} m '
                        f'-- FULL STOP (was {self._state})')
                    self._state = PROX_HOLD
                    self._prox_hold_since = now
                    self._esc_budget_logged = False
                    self._follow_v = 0.0
                    self._track_w = 0.0
                if now - self._prox_log_t > 1.0:
                    self._prox_log_t = now
                    self.get_logger().warn(
                        f'  PROX HOLD min={self._prox_min:.2f} m @ '
                        f'{math.degrees(self._prox_angle):+.0f} deg '
                        f'(resume when >= {S.PROX_RELEASE_DIST:.2f} m for {S.PROX_RELEASE_HOLD_SEC:.0f}s)')
                self._publish(0.0, linear=0.0)
                self._maybe_start_escape(now)
                return
            if self._state == PROX_HOLD:
                back = self._prox_state_before or SCANNING
                self.get_logger().info(
                    f'PROXIMITY CLEAR ({self._prox_min:.2f} m) -- resuming {back}')
                self._state = back
                self._prox_state_before = None
                self._prox_hold_since = None
                if back in (STOPPED_CONFIRM, TRACKING):
                    with self._lock:
                        self._last_person_mono = now   # give the tracker a fresh 2 s window

        # The +-90 limit applies to SCANNING only. Tracking deliberately is
        # not bounded by it -- it follows the person and is bounded by
        # TRACK_MAX_DURATION_SEC instead.
        if self._state in (WAIT_CAMERA, SCANNING):
            rel = self._scan_heading()
            if not S.check_accumulated(rel) and self._s3 is not None:
                self._s3_leave_track('nobody found in the +-80 deg sweep')
                return
            if not S.check_accumulated(rel):
                self.get_logger().error(
                    f'SCAN ROTATION LIMIT: {math.degrees(rel):+.2f} deg from '
                    f'the scan reference exceeds +-{S.HARD_LIMIT_DEG:.0f} deg '
                    f'-- stopping')
                self._fault('scan rotation limit')
                return

        if self._state in (STOPPED_CONFIRM, TRACKING):
            with self._lock:
                last_person = self._last_person_mono
                track_at = self._track_at
            clear_for = (now - last_person) if last_person else 0.0

            # The locked person is gone -> back to scanning, never switch to
            # a different person.
            if clear_for >= S.RESUME_AFTER_CLEAR_SEC:
                self._resume(clear_for)
                return

            if self._state == STOPPED_CONFIRM:
                with self._lock:
                    started = self._confirm_at
                if started and (now - started) >= S.STOP_CONFIRM_SEC:
                    self._begin_tracking(now)
                return

            # TRACKING
            if (track_at and (now - track_at) >= S.TRACK_MAX_DURATION_SEC
                    and self._s3 is None):            # scenario 3 runs until the operator stops it
                self.get_logger().error(
                    f'TRACKING TIME LIMIT {S.TRACK_MAX_DURATION_SEC:.0f}s '
                    f'reached -- stopping')
                self._fault('tracking time limit')
                self._running = False
                raise SystemExit(0)

            w, err = self._track_command()
            v, d = (self._follow_command(now) if self._follow else (0.0, None))
            rw = self._dj_rail_w()
            if rw is not None:
                # DJ 2026-11-27 3층 1116: on the recorded rail only. The coordinator picks the direction to face
                # (rail direction toward the person, or the person when beside / behind); forward only once facing
                # it within RAIL_FACE_DEG (and when the coordinator allows it -> no_forward in _publish).
                w, aligned = rw
                if not aligned:
                    v = 0.0
                    self._follow_v = 0.0
            self._publish(w, tracking=True, err=err, linear=v, dist=d)
            return

        if self._state == WAIT_CAMERA:
            if not seen:
                return

            # Preflight runs once, after the camera is alive.
            if self._preflight is None:
                self._start_preflight()
            if self._preflight == 'running':
                return
            if self._preflight is False:
                if not self._dry_run:
                    # Hard gate: never move when the base is not confirmed good.
                    self.get_logger().error(
                        'PREFLIGHT FAILED -- refusing to start in --execute. '
                        f'Activate {", ".join(S.REQUIRED_HARDWARE_COMPONENTS)} '
                        f'and {S.REQUIRED_CONTROLLER} first.',
                        throttle_duration_sec=5.0)
                    return
                self.get_logger().warn(
                    'PREFLIGHT FAILED -- continuing anyway because this is '
                    'DRY-RUN (in --execute this would refuse to start)',
                    throttle_duration_sec=10.0)

            if self._follow and not self._scan_seen:
                self.get_logger().error(
                    f'{S.SCAN_TOPIC} not received -- following needs the lidar for the '
                    f'proximity stop. Not starting.', throttle_duration_sec=5.0)
                return
            if not self._dry_run and not self._odom_seen:
                # Without odom we cannot honour the +-90 deg limit with
                # feedback. Refuse to move rather than dead-reckon blind.
                self.get_logger().error(
                    f'{S.ODOM_TOPIC} not received -- refusing to move in '
                    f'--execute. Activate {S.BASE_CONTROLLER} first.',
                    throttle_duration_sec=5.0)
                return
            self.get_logger().info(
                f'camera is live -- beginning base scan '
                f'0 -> +{math.degrees(self._amplitude):.1f} -> '
                f'-{math.degrees(self._amplitude):.1f} -> 0 deg')
            self._state = SCANNING
            self._next_waypoint()

        if self._state == SCANNING:
            self._drive(now)

    # --------------------------------------------------- obstacle escape
    def _scan_args(self):
        """(scan, r_min_valid) from the latest /scan, or (None, None)."""
        with self._lock:
            scan = self._latest_scan
        if scan is None:
            return None, None
        return scan, max(scan.range_min, S.PROX_MIN_RANGE_VALID)

    def _maybe_start_escape(self, now):
        """Called every tick of PROX_HOLD. Starts an escape for non-person obstacles."""
        if self._prox_hold_since is None or now - self._prox_hold_since < S.ESCAPE_TRIGGER_SEC:
            return
        if self._s3 is not None and self._s3.rail_face() is not None:
            # DJ 2026-11-27 3층 1116 (rail): the escape backs up, turns and drives off at an angle -> it would leave
            # the rail next to the plant equipment. On the rail the robot just stays stopped.
            if not getattr(self, '_dj_esc_logged', False):
                self.get_logger().warn('SCENARIO 3 (DJ): on the rail -- no escape manoeuvre, staying stopped')
                self._dj_esc_logged = True
            return
        self._dj_esc_logged = False
        with self._lock:
            lock_id = self._lock_id
            bearing, dist = self._last_bearing, self._last_dist
            t_p, t_d = self._last_person_mono, self._last_dist_mono
        fresh = (lock_id is not None and t_p is not None and t_d is not None
                 and now - t_p <= S.ESCAPE_PERSON_RECENT_SEC
                 and now - t_d <= S.ESCAPE_PERSON_RECENT_SEC)
        if LF.obstacle_is_person(self._prox_angle, self._prox_min, bearing, dist, fresh,
                                 S.ESCAPE_PERSON_ANGLE_TOL_RAD, S.ESCAPE_PERSON_DIST_TOL):
            return                       # it is the person: keep waiting, as before
        if not self._esc_budget.can_try(now):
            if not self._esc_budget_logged:
                self._esc_budget_logged = True
                self.get_logger().warn(
                    f'ESCAPE budget used up ({S.ESCAPE_MAX_ATTEMPTS} in '
                    f'{S.ESCAPE_WINDOW_SEC:.0f} s) -- holding until the way clears')
            return
        scan, rmin = self._scan_args()
        if scan is None:
            return
        ang_min, inc = scan.angle_min, scan.angle_increment
        rear = LF.sector_min(scan.ranges, ang_min, inc, math.pi, S.ESCAPE_REAR_HALF_RAD,
                             rmin, S.PROX_MIN_BEAMS, ignore=S.ESCAPE_SELF_HIT_ZONES)
        left = LF.sector_free_score(scan.ranges, ang_min, inc, S.ESCAPE_SIDE_CENTRE_RAD,
                                    S.ESCAPE_SIDE_HALF_RAD, rmin, S.ESCAPE_SIDE_CAP, ignore=S.ESCAPE_SELF_HIT_ZONES)
        right = LF.sector_free_score(scan.ranges, ang_min, inc, -S.ESCAPE_SIDE_CENTRE_RAD,
                                     S.ESCAPE_SIDE_HALF_RAD, rmin, S.ESCAPE_SIDE_CAP, ignore=S.ESCAPE_SELF_HIT_ZONES)
        person_side = bearing if fresh else None
        # 2026-10-19 (operator): turn toward where the robot was going -- the scan
        # sweep direction while searching, else the side the person was last seen on.
        course = None
        if self._prox_state_before in (SCANNING, WAIT_CAMERA):
            d = self._target - self._scan_heading()
            course = d if abs(d) > math.radians(2.0) else None
        elif bearing is not None:
            course = bearing
        direction, why = LF.choose_escape_turn(self._prox_angle, left, right,
                                               S.ESCAPE_PERP_TOL_RAD, person_side,
                                               S.ESCAPE_SIDE_MARGIN, course)
        self._esc_budget.record(now)
        self._esc = {'dir': direction, 'phase': None, 'started': now,
                     'attempt': self._esc_budget.used(now)}
        self.get_logger().warn('=' * 72)
        self.get_logger().warn(
            f'OBSTACLE ESCAPE #{self._esc["attempt"]}/{S.ESCAPE_MAX_ATTEMPTS}: held '
            f'{now - self._prox_hold_since:.1f}s on a non-person at '
            f'{self._prox_min:.2f} m {math.degrees(self._prox_angle):+.0f} deg '
            f'(was {self._prox_state_before}); turn {"LEFT" if direction > 0 else "RIGHT"} '
            f'-- {why}; rear {rear:.2f} m, side open L {left:.2f} / R {right:.2f} m')
        self.get_logger().warn('=' * 72)
        # 2026-10-19 (operator): back off only when the rear is clear; otherwise
        # turn in place straight away. The escape context is complete before the
        # state flips to ESCAPE.
        if rear < S.ESCAPE_REAR_CLEAR_DIST:
            self._escape_phase(ESC_TURN, now, f'rear blocked {rear:.2f} m -- no backup')
        else:
            self._escape_phase(ESC_BACKUP, now)
        if self._esc is not None:            # the heading search may already have given up
            self._state = ESCAPE

    def _escape_phase(self, phase, now, why=''):
        with self._lock:
            xy = self._odom_xy
            ol = self._openloop_dist
        self._esc.update({'phase': phase, 'phase_t0': now,
                          'pause_until': now + ESCAPE_PAUSE_SEC,
                          'xy0': xy, 'ol0': ol, 'yaw0': self._best_accum()})
        self.get_logger().info(f'  ESCAPE phase -> {phase}{(" (" + why + ")") if why else ""}')
        self._publish(0.0, linear=0.0)
        if phase == ESC_TURN and not self._escape_pick_heading(now):
            return

    def _escape_pick_heading(self, now):
        """Search the front 180 deg for the heading to escape along (from where we are now)."""
        scan, rmin = self._scan_args()
        if scan is None:
            self._escape_finish(now, False, 'no scan for the heading search')
            return False
        cl = LF.heading_clearances(scan.ranges, scan.angle_min, scan.angle_increment, rmin,
                                   S.ESCAPE_CORRIDOR_HALF, math.radians(S.ESCAPE_TURN_MAX_DEG),
                                   math.radians(S.ESCAPE_HEADING_STEP_DEG),
                                   ignore=S.ESCAPE_SELF_HIT_ZONES)
        th, why = LF.choose_escape_heading(cl, self._esc['dir'], S.ESCAPE_FRONT_CLEAR_DIST,
                                           math.radians(S.ESCAPE_TURN_MIN_DEG))
        self.get_logger().warn(
            f'  ESCAPE heading search (front 180, need {S.ESCAPE_FRONT_CLEAR_DIST:.1f} m, '
            f'preferred {"LEFT" if self._esc["dir"] > 0 else "RIGHT"}): open '
            f'{LF.describe_open(cl, S.ESCAPE_FRONT_CLEAR_DIST)} -> {why}')
        if th is None:
            self._escape_finish(now, False, why)
            return False
        self._esc['target'] = th
        self._esc['turn_dir'] = 1 if th > 0 else -1
        return True

    def _escape_travelled(self):
        """Distance since the phase began: the larger of odom and open-loop."""
        with self._lock:
            xy = self._odom_xy
            ol = self._openloop_dist
        e = self._esc
        d_odom = 0.0
        if xy is not None and e['xy0'] is not None:
            d_odom = math.hypot(xy[0] - e['xy0'][0], xy[1] - e['xy0'][1])
        return max(d_odom, ol - e['ol0'])

    def _escape_finish(self, now, ok, why):
        """ok=True: resume what we were doing. ok=False: back to the plain hold."""
        e, self._esc = self._esc, None
        self._publish(0.0, linear=0.0)
        self._follow_v = 0.0
        self._track_w = 0.0
        took = now - e['started'] if e else 0.0
        if not ok:
            self._state = PROX_HOLD
            self._prox_hold_since = now
            self._prox.latched = True
            self.get_logger().warn(f'ESCAPE ended without clearing ({why}, {took:.1f}s) -- PROX HOLD')
            return
        back = self._prox_state_before or SCANNING
        self._prox.latched = False
        self._prox_state_before = None
        self._prox_hold_since = None
        if back in (WAIT_CAMERA, SCANNING):
            # the turn moved us: sweep around where we are now (+-90 deg guard)
            new_ref = self._best_accum()
            with self._lock:
                self._scan_ref = new_ref
                self._wp_index = 0
                self._target = 0.0
            back = SCANNING
        else:
            with self._lock:
                self._last_person_mono = now        # fresh 2 s window for the tracker
        self._state = back
        self.get_logger().warn(f'ESCAPE DONE ({why}, {took:.1f}s) -- resuming {back}')

    def _escape_tick(self, now):
        e = self._esc
        scan, rmin = self._scan_args()
        if e is None or scan is None:
            self._escape_finish(now, False, 'no escape context / no scan')
            return
        ang_min, inc, rng = scan.angle_min, scan.angle_increment, scan.ranges
        body = LF.sector_min(rng, ang_min, inc, 0.0, S.ESCAPE_BODY_HALF_RAD, rmin,
                             S.PROX_MIN_BEAMS, ignore=S.ESCAPE_SELF_HIT_ZONES)
        self._prox_min = body
        if body < S.ESCAPE_BODY_CLEAR_DIST:
            self._escape_finish(now, False, f'something {body:.2f} m from base_link in the front '
                                            f'half (< {S.ESCAPE_BODY_CLEAR_DIST:.2f} m)')
            return
        if now - e['phase_t0'] > S.ESCAPE_PHASE_TIMEOUT_SEC:
            self._escape_finish(now, False, f'{e["phase"]} timeout {S.ESCAPE_PHASE_TIMEOUT_SEC:.0f}s')
            return
        if now < e['pause_until']:
            self._publish(0.0, linear=0.0)
            return

        if e['phase'] == ESC_BACKUP:
            moved = self._escape_travelled()
            rear = LF.sector_min(rng, ang_min, inc, math.pi, S.ESCAPE_REAR_HALF_RAD, rmin,
                                 S.PROX_MIN_BEAMS, ignore=S.ESCAPE_SELF_HIT_ZONES)
            if moved >= S.ESCAPE_BACK_DIST:
                self._escape_phase(ESC_TURN, now, f'backed {moved:.2f} m')
            elif rear < S.ESCAPE_REAR_CLEAR_DIST:
                self._escape_phase(ESC_TURN, now, f'rear closed {rear:.2f} m after {moved:.2f} m')
            else:
                self._publish(0.0, linear=-S.ESCAPE_BACK_SPEED, allow_reverse=True,
                              esc_tag=f'BACKUP {moved:.2f}/{S.ESCAPE_BACK_DIST:.2f} m rear {rear:.2f} m')
            return

        if e['phase'] == ESC_TURN:
            turned = abs(self._best_accum() - e['yaw0'])
            goal = abs(e['target'])
            if turned >= goal - math.radians(2.0):
                self._escape_phase(ESC_ADVANCE, now,
                                   f'turned {math.degrees(turned):.0f} deg to the open heading')
            else:
                self._publish(e['turn_dir'] * S.ESCAPE_TURN_SPEED, linear=0.0,
                              esc_tag=f'TURN {"L" if e["turn_dir"] > 0 else "R"} '
                                      f'{math.degrees(turned):.0f}/{math.degrees(goal):.0f} deg')
            return

        # ESC_ADVANCE: anything in the swept corridor ahead stops it (body
        # clearance all round is already checked above)
        blocked, dmin = LF.corridor_check(rng, ang_min, inc, S.ESCAPE_CORRIDOR_LEN,
                                          S.ESCAPE_CORRIDOR_HALF, rmin, S.PROX_MIN_BEAMS, ignore=S.ESCAPE_SELF_HIT_ZONES)
        moved = self._escape_travelled()
        if blocked:
            self._escape_finish(now, False, f'corridor blocked {dmin:.2f} m ahead '
                                            f'after {moved:.2f} m')
        elif moved >= S.ESCAPE_ADVANCE_DIST:
            self._escape_finish(now, True, f'advanced {moved:.2f} m')
        else:
            self._publish(0.0, linear=S.ESCAPE_ADVANCE_SPEED,
                          esc_tag=f'ADVANCE {moved:.2f}/{S.ESCAPE_ADVANCE_DIST:.2f} m prox {dmin:.2f} m')

    def _next_waypoint(self):
        self._wp_index = (self._wp_index + 1) % len(self._waypoints)
        self._target = self._waypoints[self._wp_index]
        self.get_logger().info(
            f'SCAN target {math.degrees(self._target):+.1f} deg '
            f'(current {math.degrees(self._scan_heading()):+.2f}, '
            f'absolute {math.degrees(self._best_accum()):+.2f})')

    def _drive(self, now):
        if self._s3 is not None:
            self._s3_search()
            return
        accum = self._scan_heading()
        err = self._target - accum
        if abs(err) < math.radians(2.0):
            self._publish(0.0)
            self._next_waypoint()
            return
        self._publish(math.copysign(self._speed, err))

    def _publish(self, w, tracking=False, err=None, linear=0.0, dist=None,
                 allow_reverse=False, esc_tag=None):
        # DJ 2026-11-27 당진: 판정 서버가 '문앞 한계'라고 하면 앞으로는 가지 않는다 (회전·후진은 그대로)
        if linear > 0.0 and self._s3 is not None and self._s3.no_forward():
            if not getattr(self, '_dj_nf_logged', False):
                self.get_logger().warn('SCENARIO 3 (DJ): DOOR LIMIT -- forward blocked by the coordinator, '
                                       'turning only')
                self._dj_nf_logged = True
            linear = 0.0
            self._follow_v = 0.0
        elif getattr(self, '_dj_nf_logged', False) and not (self._s3 is not None and self._s3.no_forward()):
            self.get_logger().warn('SCENARIO 3 (DJ): door limit cleared -- forward allowed again')
            self._dj_nf_logged = False
        t = S.check_twist(S.make_twist(w, linear, allow_reverse), allow_reverse)
        with self._lock:
            self._last_cmd_w = 0.0 if self._dry_run else t.angular.z
            self._last_cmd_v = 0.0 if self._dry_run else t.linear.x
        ftag = ''
        if self._follow and tracking:
            ftag = (f'FOLLOW dist={dist:.2f}m vx={t.linear.x:+.3f} '
                    if dist is not None else f'FOLLOW dist=--- vx={t.linear.x:+.3f} ')
        if esc_tag:
            ftag = f'ESCAPE {esc_tag} '
        if self._dry_run:
            tag = (f'TRACK err={err:+.3f} ' if tracking and err is not None
                   else ('TRACK ' if tracking else ''))
            self.get_logger().info(
                f'  [DRY-RUN] {tag}{ftag}would publish {S.CMD_VEL_TOPIC} '
                f'angular.z={t.angular.z:+.3f} rad/s linear.x={t.linear.x:+.3f} m/s '
                f'(heading {math.degrees(self._best_accum()):+.2f} deg, '
                f'prox {self._prox_min:.2f} m) '
                f'-- NOT PUBLISHED', throttle_duration_sec=1.0)
            # keep the open-loop estimate advancing so dry-run shows a real sweep
            with self._lock:
                self._last_cmd_w = t.angular.z
                self._last_cmd_v = t.linear.x
            return
        if esc_tag:
            self.get_logger().info(
                f'  ESCAPE {esc_tag} -> angular.z={t.angular.z:+.3f} rad/s '
                f'linear.x={t.linear.x:+.3f} m/s', throttle_duration_sec=1.0)
        elif tracking:
            self.get_logger().info(
                f'  TRACK err={err:+.3f} -> angular.z={t.angular.z:+.3f} rad/s '
                f'{ftag}(absolute heading {math.degrees(self._best_accum()):+.2f} deg, '
                f'prox {self._prox_min:.2f} m)',
                throttle_duration_sec=1.0)
        self._pub.publish(t)

    # ------------------------------------------------------------------- stop
    def _safe_log(self, level, msg):
        try:
            getattr(self.get_logger(), level)(msg)
        except BaseException:                              # noqa: BLE001
            try:
                print(f'[{level.upper()}] [base_scanner] {msg}', flush=True)
            except BaseException:                          # noqa: BLE001
                pass

    def _stop(self, reason, resumable=False):
        """Stop the base. Commands first, logging second, signals masked.

        resumable=True is ONLY for the person-detected stop: the base holds
        and resumes by itself once the person is gone. Every other stop
        (watchdog, accumulated limit, signal, exception) is terminal and must
        never restart the robot on its own.
        """
        with self._lock:
            if self._stop_emitted:
                return
            self._stop_emitted = True
            self._stop_reason = reason
            self._state = STOPPED_CONFIRM if resumable else STOPPED
            self._last_cmd_w = 0.0
            self._last_cmd_v = 0.0
            self._follow_v = 0.0
            if resumable:
                self._confirm_at = time.monotonic()

        prev = {}
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                prev[sig] = signal.signal(sig, signal.SIG_IGN)
            except (ValueError, OSError, RuntimeError):
                pass
        try:
            if not self._dry_run:
                # A single zero Twist can be dropped (subscriber is
                # BEST_EFFORT). Send a burst; the controller's 1.0 s
                # cmd_vel_timeout is the backstop behind that.
                stop = S.make_stop_twist()
                for _ in range(S.STOP_REPEAT_COUNT):
                    try:
                        self._pub.publish(stop)
                    except BaseException as exc:           # noqa: BLE001
                        self._safe_log('error', f'stop publish failed: {exc}')
                    time.sleep(S.STOP_REPEAT_INTERVAL)
            self._safe_log('warn',
                           f'STOP issued (reason: {reason}) -- '
                           f'{S.STOP_REPEAT_COUNT} zero Twists, final heading '
                           f'{math.degrees(self._best_accum()):+.2f} deg')
            if self._dry_run:
                self._safe_log('warn',
                               f'  [DRY-RUN] would publish {S.STOP_REPEAT_COUNT}'
                               f' zero Twists on {S.CMD_VEL_TOPIC} '
                               f'-- NOT PUBLISHED')
        finally:
            for sig, handler in prev.items():
                try:
                    signal.signal(sig, handler)
                except (ValueError, OSError, RuntimeError):
                    pass

    def shutdown(self, reason='shutdown'):
        self._running = False
        if self._pool is not None:
            try:
                self._pool.shutdown(wait=False, cancel_futures=True)
            except Exception:                              # noqa: BLE001
                pass
        self._stop(reason)
        if self._detection_report:
            self._safe_log('info', f'detection report: {self._detection_report}')
        self._safe_log('info',
                       f'run summary: state={self._state} '
                       f'reason={self._stop_reason} '
                       f'frames_in={self._frames_in} fps={self._fps:.2f} '
                       f'odom_seen={self._odom_seen} lock_id={self._lock_id} '
                       f'follow={self._follow} last_dist={self._last_dist} '
                       f'detector={self._detector} remote_ok={self._remote_ok} '
                       f'remote_err={self._remote_err} switches={self._failover.switch_count} '
                       f'prox_latched={self._prox.latched} '
                       f'heading={math.degrees(self._best_accum()):+.2f}deg '
                       f'elapsed={time.monotonic() - self._t_start:.1f}s')


def build_parser():
    p = argparse.ArgumentParser(description='YOLO person scanner (base swerve)')
    p.add_argument('--execute', action='store_true',
                   help='actually publish Twist. Default is dry-run.')
    p.add_argument('--input-topic', default='/zed/zed_node/left/image_rect_color')
    p.add_argument('--model', default='/workspace/models/yolo11n.pt')
    p.add_argument('--device', default='0')
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--scan-amplitude-deg', type=float,
                   default=S.SCAN_AMPLITUDE_DEG)
    p.add_argument('--track-kp', type=float, default=S.TRACK_KP_DEFAULT,
                   help='tracking proportional gain (safety ceilings still '
                        'apply and cannot be raised by this)')
    p.add_argument('--save-dir', default='/workspace/runs/base_scanner')
    p.add_argument('--follow', action='store_true',
                   help='phase 2: drive toward the locked person using the lidar '
                        'distance and hold at --target-dist. Enables the lidar '
                        'PROXIMITY STOP. Off by default.')
    p.add_argument('--target-dist', type=float, default=S.FOLLOW_TARGET_DIST_DEFAULT,
                   help=f'following distance from base_link [m], clamped to '
                        f'[{S.FOLLOW_TARGET_DIST_MIN}, {S.FOLLOW_TARGET_DIST_MAX}]')
    p.add_argument('--follow-kv', type=float, default=S.FOLLOW_KV_DEFAULT,
                   help='following proportional gain (ceilings still apply)')
    p.add_argument('--dist-method', choices=('cluster', 'window'), default=S.DIST_METHOD_DEFAULT,
                   help='person distance: lidar cluster under the bbox (default, falls back '
                        'to the window when nothing matches) or the old +-5 deg window only')
    p.add_argument('--detector', choices=('local', 'remote', 'auto'), default='local',
                   help='where YOLO runs: on this robot (local), on the smc3 server over '
                        '5G (remote), or remote with automatic fallback to local (auto)')
    p.add_argument('--server', default=S.REMOTE_SERVER_DEFAULT,
                   help='YOLO shim base URL, e.g. http://172.16.4.10:8011')
    p.add_argument('--coord', default='',
                   help='scenario 3: s3_coord base URL (e.g. http://172.16.4.10:8190). The robot '
                        'drives only while the coordinator says track.')
    p.add_argument('--robot-name', default='',
                   help='scenario 3: name reported to the coordinator (default: last 4 chars of hostname)')
    p.add_argument('--remote-hz', type=float, default=S.REMOTE_SEND_HZ,
                   help='max frames per second sent to the server')
    return p


def main(argv=None):
    args = build_parser().parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv[1:] if argv is None else argv)
    node = None
    exit_reason = 'normal exit'
    try:
        node = BaseScanner(args)

        def _sigterm(signum, _frame):
            nonlocal exit_reason
            exit_reason = f'signal {signum}'
            node.shutdown(exit_reason)
            raise SystemExit(0)

        signal.signal(signal.SIGTERM, _sigterm)

        ex = MultiThreadedExecutor()
        ex.add_node(node)
        try:
            ex.spin()
        finally:
            ex.remove_node(node)
    except KeyboardInterrupt:
        exit_reason = 'SIGINT'
    except SystemExit:
        pass
    except Exception as exc:                               # noqa: BLE001
        exit_reason = f'exception: {exc}'
        raise
    finally:
        if node is not None:
            try:
                node.shutdown(exit_reason)
            except BaseException:                          # noqa: BLE001
                pass
            try:
                node.destroy_node()
            except BaseException:                          # noqa: BLE001
                pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except BaseException:                              # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
