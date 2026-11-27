#!/usr/bin/env python3
"""person_scanner -- scan the head left/right, stop as soon as a person is seen.

Sequence (GOAL.md):
    0 deg -> +LIMIT -> -LIMIT -> 0 deg, repeating, at <= 0.3 rad/s.
    Every frame is run through YOLO.  After CONSECUTIVE_HITS_TO_STOP frames in
    a row containing a person (class 0, conf >= 0.5) the head stops
    immediately and stays stopped, while the node stays alive.

Rotation mechanism
------------------
GOAL.md orders the options head/neck > waist > base driving.  The robot has a
real head yaw joint (head_joint2 under head_controller), so option 1 applies
and the lower-priority options are never used.

Base driving is deliberately NOT IMPLEMENTED.  If the head controller is
unavailable this node aborts rather than silently escalating to driving the
base -- an unattended fallback that moves the whole robot is exactly the kind
of thing that should require a human decision.

Safety
------
All limits live in safety.py as module constants and cannot be overridden by
any parameter or flag.  Every command passes assert_yaw_ok() before it is
emitted.  Whatever happens -- normal exit, person found, watchdog, absolute
timeout, exception, SIGINT, SIGTERM -- the node emits a stop on the way out.

Default mode is --dry-run: commands are logged, never published.  Real motion
requires an explicit --execute.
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
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from yolo_detector import safety
from yolo_detector.image_utils import imgmsg_to_bgr
from yolo_detector.safety import (
    ABSOLUTE_TIMEOUT_SEC,
    CAMERA_WATCHDOG_SEC,
    CONF_THRESHOLD,
    CONSECUTIVE_HITS_TO_STOP,
    HEAD_ACTION,
    HEAD_YAW_JOINT,
    PERSON_CLASS_ID,
    SCAN_ANGULAR_SPEED,
    assert_yaw_ok,
    check_speed,
    clamp_yaw,
)

# Node states
WAIT_CAMERA = 'WAIT_CAMERA'
SCANNING = 'SCANNING'
STOPPED = 'STOPPED'


class PersonScanner(Node):

    def __init__(self, args):
        super().__init__('person_scanner')
        self._args = args
        self._dry_run = not args.execute
        self._cbg = ReentrantCallbackGroup()

        mode = 'DRY-RUN (no command will be published)' if self._dry_run \
            else '*** EXECUTE (the robot will physically move) ***'
        self.get_logger().info('=' * 72)
        self.get_logger().info(f'person_scanner starting -- mode: {mode}')
        for line in safety.describe().splitlines():
            self.get_logger().info(line)
        self.get_logger().info('=' * 72)

        # --- scan geometry -------------------------------------------------
        # Requested amplitude is clamped into the verified envelope.  We log
        # loudly when the request had to be reduced.
        requested = math.radians(args.scan_amplitude_deg)
        self._amplitude = clamp_yaw(requested)
        if abs(requested - self._amplitude) > 1e-6:
            self.get_logger().warn(
                f'requested scan amplitude '
                f'{math.degrees(requested):.1f} deg exceeds the verified head '
                f'limit and was clamped to '
                f'{math.degrees(self._amplitude):.2f} deg')
        self._speed = check_speed(SCAN_ANGULAR_SPEED)

        # 0 -> +A -> -A -> 0, then repeat.
        self._waypoints = [0.0, self._amplitude, -self._amplitude, 0.0]
        self._wp_index = 0

        # --- motion state ---------------------------------------------------
        self._state = WAIT_CAMERA
        self._yaw = 0.0                # best estimate of current yaw
        self._yaw_from_joint_states = None
        self._leg_active = False
        self._leg_start_t = 0.0
        self._leg_from = 0.0
        self._leg_to = 0.0
        self._leg_duration = 0.0
        self._goal_handle = None
        self._stop_emitted = False
        self._stop_reason = None
        self._lock = threading.Lock()

        # --- detection state -------------------------------------------------
        self._consecutive = 0
        self._last_frame_mono = None
        self._first_frame_seen = False
        self._latest_frame = None
        self._latest_stamp = None
        self._frames_in = 0
        self._infer_count = 0
        self._infer_t0 = None
        self._fps = 0.0
        self._detection_report = None
        self._running = True

        self._t_start = time.monotonic()

        # --- YOLO -------------------------------------------------------------
        from ultralytics import YOLO  # imported late so --help stays fast
        self.get_logger().info(f'loading YOLO model: {args.model}')
        self._model = YOLO(args.model)
        self._device = args.device
        self._imgsz = args.imgsz

        # --- ROS wiring --------------------------------------------------------
        sensor_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._sub = self.create_subscription(
            Image, args.input_topic, self._on_image, sensor_qos,
            callback_group=self._cbg)
        self.get_logger().info(f'subscribing to image topic: {args.input_topic}')

        self.create_subscription(
            JointState, '/joint_states', self._on_joint_states, 10,
            callback_group=self._cbg)

        self._action = ActionClient(
            self, FollowJointTrajectory, HEAD_ACTION,
            callback_group=self._cbg)

        os.makedirs(args.save_dir, exist_ok=True)
        self._save_dir = args.save_dir

        # inference thread -- keeps the executor free, and lets us drop frames
        self._infer_thread = threading.Thread(
            target=self._inference_loop, name='yolo-infer', daemon=True)
        self._infer_thread.start()

        # control loop at 10 Hz
        self._timer = self.create_timer(
            0.1, self._control_tick, callback_group=self._cbg)

    # ------------------------------------------------------------------ input
    def _on_image(self, msg: Image):
        with self._lock:
            self._latest_frame = msg          # keep ONLY the newest frame
            self._latest_stamp = msg.header.stamp
            self._last_frame_mono = time.monotonic()
            self._frames_in += 1
            if not self._first_frame_seen:
                self._first_frame_seen = True
                self.get_logger().info(
                    f'first camera frame received ({msg.width}x{msg.height}, '
                    f'encoding={msg.encoding})')

    def _on_joint_states(self, msg: JointState):
        try:
            i = msg.name.index(HEAD_YAW_JOINT)
        except ValueError:
            return
        with self._lock:
            self._yaw_from_joint_states = msg.position[i]

    # -------------------------------------------------------------- inference
    def _inference_loop(self):
        while self._running:
            with self._lock:
                msg = self._latest_frame
                self._latest_frame = None     # consume -> natural frame drop
            if msg is None:
                time.sleep(0.005)
                continue
            try:
                frame = imgmsg_to_bgr(msg)
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().error(f'image conversion failed: {exc}')
                continue

            try:
                res = self._model.predict(
                    frame, imgsz=self._imgsz, conf=CONF_THRESHOLD,
                    classes=[PERSON_CLASS_ID], device=self._device,
                    verbose=False)[0]
            except Exception as exc:                       # noqa: BLE001
                self.get_logger().error(f'YOLO inference failed: {exc}')
                continue

            persons = []
            for b in res.boxes:
                cls = int(b.cls.item())
                conf = float(b.conf.item())
                if cls == PERSON_CLASS_ID and conf >= CONF_THRESHOLD:
                    persons.append((conf, [round(v, 1) for v in
                                           b.xyxy[0].tolist()]))

            self._infer_count += 1
            now = time.monotonic()
            if self._infer_t0 is None:
                self._infer_t0 = now
            elif now - self._infer_t0 >= 2.0:
                self._fps = self._infer_count / (now - self._infer_t0)
                self.get_logger().info(
                    f'YOLO {self._fps:.1f} FPS  (frames_in={self._frames_in})')
                self._infer_count = 0
                self._infer_t0 = now

            self._handle_detection(persons, res, frame)

    def _handle_detection(self, persons, res, frame):
        with self._lock:
            if self._state == STOPPED:
                return
            if persons:
                self._consecutive += 1
                best = max(persons)[0]
                self.get_logger().info(
                    f'DETECT person x{len(persons)} best_conf={best:.2f} '
                    f'streak={self._consecutive}/{CONSECUTIVE_HITS_TO_STOP}')
            else:
                if self._consecutive:
                    self.get_logger().info(
                        f'no person -- streak reset '
                        f'({self._consecutive} -> 0)')
                self._consecutive = 0
                return
            reached = self._consecutive >= CONSECUTIVE_HITS_TO_STOP

        if reached:
            shot = self._save_shot(res, frame)
            self._detection_report = {
                'persons': persons,
                'screenshot': shot,
                'yaw_deg': math.degrees(self._yaw),
                'time': datetime.now().isoformat(timespec='seconds'),
            }
            self.get_logger().info('*' * 72)
            self.get_logger().info(
                f'PERSON CONFIRMED after {CONSECUTIVE_HITS_TO_STOP} '
                f'consecutive frames -- STOPPING NOW')
            for conf, box in persons:
                self.get_logger().info(f'    conf={conf:.3f} xyxy={box}')
            self.get_logger().info(f'    head yaw at stop: '
                                   f'{math.degrees(self._yaw):+.2f} deg')
            self.get_logger().info(f'    screenshot: {shot}')
            self.get_logger().info('*' * 72)
            self._stop('person detected')

    def _save_shot(self, res, frame):
        try:
            import cv2
            annotated = res.plot()
            ts = datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(self._save_dir, f'detection_{ts}.jpg')
            cv2.imwrite(path, annotated)
            raw = os.path.join(self._save_dir, f'detection_{ts}_raw.jpg')
            cv2.imwrite(raw, frame)
            return path
        except Exception as exc:                           # noqa: BLE001
            self.get_logger().error(f'could not save screenshot: {exc}')
            return None

    # ---------------------------------------------------------------- control
    def _control_tick(self):
        now = time.monotonic()

        # (1) absolute timeout -- highest priority
        if now - self._t_start >= ABSOLUTE_TIMEOUT_SEC:
            if self._state != STOPPED:
                self.get_logger().error(
                    f'ABSOLUTE TIMEOUT {ABSOLUTE_TIMEOUT_SEC:.0f}s reached '
                    f'-- stopping and shutting down')
                self._stop('absolute timeout')
            self._running = False
            raise SystemExit(0)

        if self._state == STOPPED:
            return

        # (2) camera watchdog
        with self._lock:
            last = self._last_frame_mono
            seen = self._first_frame_seen
        if seen and last is not None and (now - last) > CAMERA_WATCHDOG_SEC:
            self.get_logger().error(
                f'CAMERA WATCHDOG: no frame for {now - last:.2f}s '
                f'(limit {CAMERA_WATCHDOG_SEC}s) -- stopping')
            self._stop('camera watchdog')
            return

        # (3) do not move blind -- wait for the camera before scanning at all
        if self._state == WAIT_CAMERA:
            if not seen:
                return
            if not self._dry_run and not self._action.server_is_ready():
                self._action.wait_for_server(timeout_sec=0.0)
                if not self._action.server_is_ready():
                    self.get_logger().warn(
                        f'waiting for action server {HEAD_ACTION} ...',
                        throttle_duration_sec=5.0)
                    return
            self.get_logger().info(
                'camera is live -- beginning scan sequence '
                f'0 -> +{math.degrees(self._amplitude):.2f} -> '
                f'-{math.degrees(self._amplitude):.2f} -> 0 deg')
            self._state = SCANNING

        # (4) scanning
        if self._state == SCANNING:
            self._advance_scan(now)

    def _advance_scan(self, now):
        if self._leg_active:
            frac = 1.0 if self._leg_duration <= 0 else \
                min(1.0, (now - self._leg_start_t) / self._leg_duration)
            self._yaw = self._leg_from + (self._leg_to - self._leg_from) * frac
            if self._yaw_from_joint_states is not None and not self._dry_run:
                self._yaw = self._yaw_from_joint_states
            if frac >= 1.0:
                self._leg_active = False
                self.get_logger().info(
                    f'  leg complete -> yaw {math.degrees(self._leg_to):+.2f} deg')
            return

        # start the next leg
        self._wp_index = (self._wp_index + 1) % len(self._waypoints)
        target = assert_yaw_ok(self._waypoints[self._wp_index])
        start = self._yaw
        delta = abs(target - start)
        if delta < 1e-4:
            return
        duration = delta / self._speed
        self._leg_from, self._leg_to = start, target
        self._leg_duration, self._leg_start_t = duration, now
        self._leg_active = True

        self.get_logger().info(
            f'SCAN leg: {math.degrees(start):+.2f} -> '
            f'{math.degrees(target):+.2f} deg  '
            f'({delta / duration:.3f} rad/s, {duration:.2f}s)')
        self._send_trajectory(target, duration)

    # --------------------------------------------------------------- commands
    def _send_trajectory(self, target_rad, duration_s):
        target_rad = assert_yaw_ok(target_rad)
        traj = JointTrajectory()
        traj.joint_names = [HEAD_YAW_JOINT]   # partial goal: pitch untouched
        pt = JointTrajectoryPoint()
        pt.positions = [target_rad]
        pt.velocities = [0.0]
        pt.time_from_start = Duration(
            sec=int(duration_s),
            nanosec=int((duration_s % 1.0) * 1e9))
        traj.points = [pt]

        if self._dry_run:
            self.get_logger().info(
                f'  [DRY-RUN] would send {HEAD_ACTION} '
                f'{HEAD_YAW_JOINT}={target_rad:+.4f} rad '
                f'({math.degrees(target_rad):+.2f} deg) '
                f'over {duration_s:.2f}s -- NOT PUBLISHED')
            return

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        fut = self._action.send_goal_async(goal)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, fut):
        try:
            handle = fut.result()
        except Exception as exc:                           # noqa: BLE001
            self.get_logger().error(f'goal send failed: {exc}')
            return
        if not handle.accepted:
            self.get_logger().error('trajectory goal REJECTED by controller')
            self._stop('goal rejected')
            return
        self._goal_handle = handle

    def _safe_log(self, level, msg):
        """Log without ever letting logging abort the stop sequence.

        rclpy's logger can raise (e.g. a pending KeyboardInterrupt surfacing
        inside it during shutdown). That must never prevent the robot from
        being told to stop, so every log on the stop path goes through here
        and falls back to a plain print.
        """
        try:
            getattr(self.get_logger(), level)(msg)
        except BaseException:                              # noqa: BLE001
            try:
                print(f'[{level.upper()}] [person_scanner] {msg}', flush=True)
            except BaseException:                          # noqa: BLE001
                pass

    def _stop(self, reason):
        """Emit a stop. Idempotent, safe from any thread and during shutdown.

        Ordering matters: the actual motion-stop commands are issued BEFORE
        any logging. Gate 5 caught the original ordering aborting inside the
        logger on SIGINT (`Fatal Python error: Aborted`), which in --execute
        would have skipped the hold command entirely.
        """
        with self._lock:
            if self._stop_emitted:
                return
            self._stop_emitted = True
            self._stop_reason = reason
            self._state = STOPPED
            self._leg_active = False

        # Make the stop path uninterruptible: a second SIGINT/SIGTERM must not
        # be able to kill us midway through issuing the stop. Only possible on
        # the main thread; _stop may also be called from the inference thread.
        prev = {}
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                prev[sig] = signal.signal(sig, signal.SIG_IGN)
            except (ValueError, OSError, RuntimeError):
                pass

        try:
            held = assert_yaw_ok(clamp_yaw(self._yaw))

            if not self._dry_run:
                # COMMANDS FIRST. Cancel whatever is running, then explicitly
                # command the current position so the controller holds rather
                # than coasting.
                try:
                    if self._goal_handle is not None:
                        self._goal_handle.cancel_goal_async()
                except BaseException as exc:               # noqa: BLE001
                    self._safe_log('error', f'cancel failed: {exc}')
                try:
                    goal = FollowJointTrajectory.Goal()
                    goal.trajectory.joint_names = [HEAD_YAW_JOINT]
                    pt = JointTrajectoryPoint()
                    pt.positions = [held]
                    pt.velocities = [0.0]
                    pt.time_from_start = Duration(sec=0, nanosec=200_000_000)
                    goal.trajectory.points = [pt]
                    self._action.send_goal_async(goal)
                except BaseException as exc:               # noqa: BLE001
                    self._safe_log('error', f'hold command failed: {exc}')

            # Logging comes last -- it can no longer cost us the stop.
            self._safe_log('warn',
                           f'STOP issued (reason: {reason}) -- holding '
                           f'{HEAD_YAW_JOINT} at {math.degrees(held):+.2f} deg')
            if self._dry_run:
                self._safe_log('warn',
                               f'  [DRY-RUN] would cancel the active goal and '
                               f'hold {held:+.4f} rad -- NOT PUBLISHED')
        finally:
            for sig, handler in prev.items():
                try:
                    signal.signal(sig, handler)
                except (ValueError, OSError, RuntimeError):
                    pass

    # --------------------------------------------------------------- teardown
    def shutdown(self, reason='shutdown'):
        self._running = False
        self._stop(reason)
        if self._detection_report:
            self._safe_log('info',
                           f'final detection report: {self._detection_report}')
        self._safe_log('info',
                       f'run summary: state={self._state} '
                       f'reason={self._stop_reason} '
                       f'frames_in={self._frames_in} '
                       f'last_fps={self._fps:.2f} '
                       f'elapsed={time.monotonic() - self._t_start:.1f}s')


def build_parser():
    p = argparse.ArgumentParser(description='YOLO person scanner (head yaw)')
    p.add_argument('--execute', action='store_true',
                   help='actually publish motion commands. Default is dry-run.')
    p.add_argument('--input-topic',
                   default='/zed/zed_node/left/image_rect_color')
    p.add_argument('--model', default='/workspace/models/yolo11n.pt')
    p.add_argument('--device', default='0')
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--scan-amplitude-deg', type=float, default=90.0,
                   help='requested half-amplitude; always clamped to the '
                        'verified head limit')
    p.add_argument('--save-dir', default='/workspace/runs/person_scanner')
    return p


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    ros_args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    args = build_parser().parse_args(ros_args)

    rclpy.init(args=argv)
    node = None
    exit_reason = 'normal exit'
    try:
        node = PersonScanner(args)

        def _sigterm(signum, _frame):
            nonlocal exit_reason
            exit_reason = f'signal {signum}'
            node.get_logger().warn(f'received signal {signum} -- stopping')
            node.shutdown(exit_reason)
            raise SystemExit(0)

        signal.signal(signal.SIGTERM, _sigterm)

        executor = MultiThreadedExecutor()
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.remove_node(node)
    except KeyboardInterrupt:
        exit_reason = 'SIGINT'
    except SystemExit:
        pass
    except Exception as exc:                               # noqa: BLE001
        exit_reason = f'exception: {exc}'
        raise
    finally:
        # Whatever path got us here, the robot must be told to stop.
        if node is not None:
            try:
                node.shutdown(exit_reason)
            except Exception:                              # noqa: BLE001
                pass
            try:
                node.destroy_node()
            except Exception:                              # noqa: BLE001
                pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:                                  # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
