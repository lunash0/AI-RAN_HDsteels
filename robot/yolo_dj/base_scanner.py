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
import math
import os
import signal
import sys
import threading
import time
from datetime import datetime

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image

from yolo_detector import base_safety as S
from yolo_detector.image_utils import imgmsg_to_bgr

try:
    from controller_manager_msgs.srv import (ListControllers,
                                             ListHardwareComponents)
    _CM_SRV = True
except Exception:                                          # noqa: BLE001
    _CM_SRV = False

WAIT_CAMERA = 'WAIT_CAMERA'
SCANNING = 'SCANNING'
STOPPED = 'STOPPED'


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
        self._detection_report = None

        self._t_start = time.monotonic()

        from ultralytics import YOLO
        self.get_logger().info(f'loading YOLO model: {args.model}')
        self._model = YOLO(args.model)
        self._device = args.device
        self._imgsz = args.imgsz

        sensor_qos = QoSProfile(depth=1,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image, args.input_topic, self._on_image,
                                 sensor_qos, callback_group=self._cbg)
        self.get_logger().info(f'subscribing to image topic: {args.input_topic}')

        self.create_subscription(Odometry, S.ODOM_TOPIC, self._on_odom,
                                 10, callback_group=self._cbg)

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
            if not self._first_frame_seen:
                self._first_frame_seen = True
                self.get_logger().info(
                    f'first camera frame received ({msg.width}x{msg.height}, '
                    f'encoding={msg.encoding})')

    def _on_odom(self, msg):
        y = yaw_from_quat(msg.pose.pose.orientation)
        with self._lock:
            self._odom_seen = True
            self._last_odom_mono = time.monotonic()
            self._odom_yaw = y
            if self._odom_yaw_start is None:
                self._odom_yaw_start = y
                self._odom_last = y
            else:
                self._odom_accum += wrap_pi(y - self._odom_last)
                self._odom_last = y

    # -------------------------------------------------------------- inference
    def _inference_loop(self):
        while self._running:
            with self._lock:
                msg, self._latest_frame = self._latest_frame, None
            if msg is None:
                time.sleep(0.005)
                continue
            try:
                frame = imgmsg_to_bgr(msg)
                res = self._model.predict(
                    frame, imgsz=self._imgsz, conf=S.CONF_THRESHOLD,
                    classes=[S.PERSON_CLASS_ID], device=self._device,
                    verbose=False)[0]
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().error(f'inference failed: {exc}')
                continue

            persons = [(float(b.conf.item()),
                        [round(v, 1) for v in b.xyxy[0].tolist()])
                       for b in res.boxes
                       if int(b.cls.item()) == S.PERSON_CLASS_ID
                       and float(b.conf.item()) >= S.CONF_THRESHOLD]

            self._infer_count += 1
            now = time.monotonic()
            if self._infer_t0 is None:
                self._infer_t0 = now
            elif now - self._infer_t0 >= 2.0:
                self._fps = self._infer_count / (now - self._infer_t0)
                self.get_logger().info(
                    f'YOLO {self._fps:.1f} FPS (frames_in={self._frames_in})')
                self._infer_count, self._infer_t0 = 0, now

            self._handle_detection(persons, res, frame)

    def _handle_detection(self, persons, res, frame):
        with self._lock:
            if self._state == STOPPED:
                return
            if not persons:
                if self._consecutive:
                    self.get_logger().info(
                        f'no person -- streak reset ({self._consecutive} -> 0)')
                self._consecutive = 0
                return
            self._consecutive += 1
            self.get_logger().info(
                f'DETECT person x{len(persons)} '
                f'best_conf={max(persons)[0]:.2f} '
                f'streak={self._consecutive}/{S.CONSECUTIVE_HITS_TO_STOP}')
            reached = self._consecutive >= S.CONSECUTIVE_HITS_TO_STOP

        if reached:
            shot = self._save_shot(res, frame)
            self._detection_report = {
                'persons': persons, 'screenshot': shot,
                'heading_deg': math.degrees(self._best_accum()),
                'time': datetime.now().isoformat(timespec='seconds'),
            }
            self.get_logger().info('*' * 72)
            self.get_logger().info(
                f'PERSON CONFIRMED after {S.CONSECUTIVE_HITS_TO_STOP} '
                f'consecutive frames -- STOPPING BASE NOW')
            for conf, box in persons:
                self.get_logger().info(f'    conf={conf:.3f} xyxy={box}')
            self.get_logger().info(
                f'    heading at stop: {math.degrees(self._best_accum()):+.2f} deg')
            self.get_logger().info(f'    screenshot: {shot}')
            self.get_logger().info('*' * 72)
            self._stop('person detected')

    def _save_shot(self, res, frame):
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

    # ---------------------------------------------------------------- control
    def _control_tick(self):
        now = time.monotonic()
        dt = 0.0 if self._last_tick is None else now - self._last_tick
        self._last_tick = now

        # open-loop integration of whatever we last commanded
        with self._lock:
            self._openloop_accum += self._last_cmd_w * dt

        if now - self._t_start >= S.ABSOLUTE_TIMEOUT_SEC:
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
            self.get_logger().error(
                f'CAMERA WATCHDOG: no frame for {now - last:.2f}s '
                f'(limit {S.CAMERA_WATCHDOG_SEC}s) -- stopping')
            self._stop('camera watchdog')
            return

        # Odom watchdog: armed only once odom has been seen, so a run that
        # never had odom is handled by the preflight/execute gate instead.
        if (odom_seen and odom_last is not None
                and (now - odom_last) > S.ODOM_WATCHDOG_SEC):
            self.get_logger().error(
                f'ODOM WATCHDOG: no /odom for {now - odom_last:.2f}s '
                f'(limit {S.ODOM_WATCHDOG_SEC}s) -- rotation feedback lost, '
                f'stopping')
            self._stop('odom watchdog')
            return

        accum = self._best_accum()
        if not S.check_accumulated(accum):
            self.get_logger().error(
                f'ACCUMULATED ROTATION LIMIT: {math.degrees(accum):+.2f} deg '
                f'exceeds +-{S.HARD_LIMIT_DEG:.0f} deg -- stopping')
            self._stop('accumulated rotation limit')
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

    def _next_waypoint(self):
        self._wp_index = (self._wp_index + 1) % len(self._waypoints)
        self._target = self._waypoints[self._wp_index]
        self.get_logger().info(
            f'SCAN target heading {math.degrees(self._target):+.1f} deg '
            f'(current {math.degrees(self._best_accum()):+.2f})')

    def _drive(self, now):
        accum = self._best_accum()
        err = self._target - accum
        if abs(err) < math.radians(2.0):
            self._publish(0.0)
            self._next_waypoint()
            return
        self._publish(math.copysign(self._speed, err))

    def _publish(self, w):
        t = S.check_twist(S.make_twist(w))
        with self._lock:
            self._last_cmd_w = 0.0 if self._dry_run else t.angular.z
        if self._dry_run:
            self.get_logger().info(
                f'  [DRY-RUN] would publish {S.CMD_VEL_TOPIC} '
                f'angular.z={t.angular.z:+.3f} rad/s '
                f'(heading {math.degrees(self._best_accum()):+.2f} deg) '
                f'-- NOT PUBLISHED', throttle_duration_sec=1.0)
            # keep the open-loop estimate advancing so dry-run shows a real sweep
            with self._lock:
                self._last_cmd_w = t.angular.z
            return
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

    def _stop(self, reason):
        """Stop the base. Commands first, logging second, signals masked."""
        with self._lock:
            if self._stop_emitted:
                return
            self._stop_emitted = True
            self._stop_reason = reason
            self._state = STOPPED
            self._last_cmd_w = 0.0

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
        self._stop(reason)
        if self._detection_report:
            self._safe_log('info', f'detection report: {self._detection_report}')
        self._safe_log('info',
                       f'run summary: state={self._state} '
                       f'reason={self._stop_reason} '
                       f'frames_in={self._frames_in} fps={self._fps:.2f} '
                       f'odom_seen={self._odom_seen} '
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
    p.add_argument('--save-dir', default='/workspace/runs/base_scanner')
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
