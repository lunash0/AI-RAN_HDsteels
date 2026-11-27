#!/usr/bin/env python3
"""Hard-coded safety limits for BASE (swerve) in-place rotation.

Module-level constants on purpose: none of these may be overridden by a ROS
parameter, a launch argument or a CLI flag. Everything that can move the base
goes through :func:`make_stop_twist` / :func:`check_twist`.

Why the base is treated as more dangerous than the head
-------------------------------------------------------
The head moves a ~1 kg assembly through +-20 deg. The base rotates the entire
robot. So relative to the head version: max angular speed 0.30 -> 0.20 rad/s,
and absolute timeout 600 -> 60 s (operator's instruction).

*** THE CONTROLLER WILL NOT LIMIT US ***
Read from the robot's own config
(ffw_sg2_rev1_follower/ffw_sg2_follower_ai_hardware_controller.yaml):

    swerve_drive_controller:
      enabled_speed_limits: false        <-- limits DISABLED
      enabled_steering_angular_limit: false
      angular:
        z:
          has_velocity_limits: false     <-- angular z velocity NOT limited
          max_velocity: 1.7              (declared but not enforced)

Because `enabled_speed_limits` is false, the declared 1.7 rad/s / 1.5 rad/s^2
are NOT applied by the controller. Whatever Twist we publish goes through.
That makes the constants in this file the ONLY thing standing between a typo
and a 1.7 rad/s spin of the whole robot. Treat them accordingly.

Useful property we DO get from the controller:
    cmd_vel_timeout: 1.0   # [sec]
so if we stop publishing for >1 s the controller stops the base by itself.
That is a dead-man backstop, not a substitute for our own stop.
"""

import math

from geometry_msgs.msg import Twist

# ---------------------------------------------------------------------------
# Interface (verified live, not guessed)
#   ros2 topic info /cmd_vel -v  ->  Type: geometry_msgs/msg/Twist
#                                    Subscription count: 1
#                                    Node name: swerve_drive_controller
#   No remap exists for /cmd_vel in any ffw_bringup launch file (checked).
# ---------------------------------------------------------------------------
CMD_VEL_TOPIC = '/cmd_vel'
CMD_VEL_TYPE = 'geometry_msgs/msg/Twist'
BASE_CONTROLLER = 'swerve_drive_controller'
ODOM_TOPIC = '/odom'

# ---------------------------------------------------------------------------
# Angular limits
# ---------------------------------------------------------------------------
MAX_ANGULAR_SPEED = 0.50        # rad/s -- operator's hard ceiling, never exceed
SCAN_ANGULAR_SPEED = 0.15       # what we actually command, deliberately under

# Rotation limit for SCANNING, measured from the CURRENT SCAN REFERENCE.
#
# Changed 2026-08-04 on operator instruction. It used to be measured from the
# heading the run started at, and it applied during tracking too -- which meant
# a person walking steadily in one direction drained the budget and killed the
# run (observed: locked on at +47 deg, chased to -90 deg, terminal stop).
#
# Now:
#   SCANNING  bounded to +-HARD_LIMIT_DEG around the scan reference
#   TRACKING  NOT bounded by this -- the robot follows the person as far as
#             needed. Tracking is instead bounded by TRACK_MAX_DURATION_SEC.
#   on target loss  the scan reference is re-zeroed to wherever the robot is
#             standing, and scanning resumes +-HARD_LIMIT_DEG around THAT.
#
# Consequence to be aware of: total rotation away from the original heading is
# now unbounded across repeated track-and-resume cycles. At the tracking
# ceiling that is at most TRACK_MAX_DURATION_SEC * TRACK_MAX_ANGULAR_SPEED
# per tracking episode.
HARD_LIMIT_DEG = 90.0
HARD_LIMIT_RAD = math.radians(HARD_LIMIT_DEG)
# Scan turnaround sits inside the hard limit so that normal operation never
# rides the trip point; the remaining 10 deg is margin for overshoot/latency.
SCAN_AMPLITUDE_DEG = 80.0
SCAN_AMPLITUDE_RAD = math.radians(SCAN_AMPLITUDE_DEG)

# ---------------------------------------------------------------------------
# Timing
# ---------------------------------------------------------------------------
CMD_PUBLISH_HZ = 20.0           # >= 10 Hz required; also feeds cmd_vel_timeout
STOP_REPEAT_COUNT = 15          # >= 10 consecutive zero Twists on stop
STOP_REPEAT_INTERVAL = 0.05     # s between repeats
CAMERA_WATCHDOG_SEC = 1.0
# Separate, tighter watchdog for odometry. /odom is the ONLY feedback proving
# how far we have actually turned, and ffw_sg2_base has already died twice
# mid-session (BulkRead Rx Fail -> BULK_READ_FAIL -> hardware component
# deactivated, 02:45 and 02:57 on 2026-08-04). If that happens while we are
# rotating, /odom stops and we are turning blind -- so this must trip fast.
ODOM_WATCHDOG_SEC = 0.5

# Absolute run timeout. None = NO TIME BOUND.
#
# Operator decision 2026-08-04: the scan must keep sweeping until a person
# appears, so the 60 s cap was removed. Be aware of what this does and does
# not leave in place.
#
# Still bounds a run:      camera watchdog 1.0 s
#                          odom watchdog 0.5 s
#                          person detected -> hold
#                          SIGINT / SIGTERM / exception
# Does NOT bound a run:    the +-90 deg accumulated limit. The scan oscillates
#                          inside +-80 deg, so that trip point is never reached
#                          during normal sweeping.
#
# Net effect: with this None the node rotates indefinitely until one of the
# first group fires. The startup banner says so on every run.
ABSOLUTE_TIMEOUT_SEC = None

# After a person-triggered stop, resume scanning once the person has been
# absent continuously for this long. Deliberately much longer than the 3-frame
# confirmation, so the robot cannot flap between stop and go on a detection
# that flickers at the edge of the confidence threshold.
RESUME_AFTER_CLEAR_SEC = 2.0

# Preflight: ALL of these must be active before we are allowed to move.
#
# In-place swerve rotation needs BOTH dynamixel buses, because the wheels are
# split across two hardware components (verified from the ros2_control xacros,
# not guessed):
#
#   ffw_sg2_base      /dev/ttyUSB0   dxl 102,104,106   *_wheel_drive  (drive)
#   ffw_sg2_follower  /dev/follower  dxl 101,103,105   *_wheel_steer  (steer)
#                     (= ttyUSB4)    + arms/head/lift/gripper
#
# An earlier version of this file only required ffw_sg2_base. That was wrong:
# with the follower component down the steering joints are unavailable, so the
# swerve controller cannot aim the modules and "in-place rotation" would be
# commanded against wheels that cannot steer.
REQUIRED_HARDWARE_COMPONENTS = ('ffw_sg2_base', 'ffw_sg2_follower')
REQUIRED_CONTROLLER = 'swerve_drive_controller'

# ---------------------------------------------------------------------------
# Tracking (phase 1 feature, 2026-08-04)
#
# After a person is confirmed the base first STOPS and proves it, and only then
# starts nudging itself to keep that person centred. "It stops when it sees a
# person" must stay visible in the log -- it must not be swallowed by tracking.
# ---------------------------------------------------------------------------
STOP_CONFIRM_SEC = 1.0          # hold fully stopped this long before tracking

TRACK_KP_DEFAULT = 1.2          # angular.z = TRACK_SIGN * Kp * err  (10-20 operator: x1.5, was 0.6)
TRACK_MAX_ANGULAR_SPEED = 0.45 # 11-08 operator: x2.5 (was 0.18)
# # 10-20 operator: x1.5 (was 0.12) -- a person stepping sideways was lost;
                                # still under MAX_ANGULAR_SPEED 0.20
TRACK_DEADBAND = 0.10           # |err| under this -> command exactly 0
TRACK_SLEW_PER_TICK = 0.10     # max change of angular.z per control tick (10-20: x1.5, was 0.03)
TRACK_ERR_WINDOW = 3            # moving average over this many detections
TRACK_MAX_DURATION_SEC = 180.0  # stop and exit after tracking this long

# Sign of the correction. err > 0 means the person is RIGHT of centre, and the
# robot must turn right, which is negative angular.z under REP-103 (+z = CCW).
#
# VERIFIED ON THE ROBOT 2026-08-04 (--execute at a reduced Kp): the operator
# stepped right and the base followed them. -1.0 is correct; do not flip it
# without repeating that test, because the wrong sign makes this P loop diverge
# instead of converge.
TRACK_SIGN = -1.0

# ByteTrack config and the confidence we feed IT (not the confidence we accept).
# The detector runs at TRACKER_INPUT_CONF so ByteTrack can associate weak
# boxes; CONF_THRESHOLD below is still what counts as "a person".
TRACKER_CFG = '/workspace/bytetrack_ffw.yaml'
TRACKER_INPUT_CONF = 0.10

# ---------------------------------------------------------------------------
# Detection (unchanged from the head version, per GOAL.md)
# ---------------------------------------------------------------------------
CONSECUTIVE_HITS_TO_STOP = 3
PERSON_CLASS_ID = 0
CONF_THRESHOLD = 0.50

# ---------------------------------------------------------------------------
# Following (phase 2 feature, 2026-09-30) -- the base may now DRIVE FORWARD.
#
# Operator decision 2026-09-30: distance comes from the merged 2D lidar /scan
# ONLY (ZED depth stays off). The lidar plane is at 0.344 m, so it sees legs
# and any obstacle taller than ~35 cm; the test course contains nothing that
# is visible only from above.
#
# Two independent mechanisms share the lidar:
#   * person distance  -> P control on linear.x toward FOLLOW_TARGET_DIST
#   * PROXIMITY STOP   -> anything (person or obstacle) closer than
#                         PROX_STOP_DIST in the forward sector => full stop.
#                         Checked every control tick BEFORE anything else and
#                         independent of the person detector.
# ---------------------------------------------------------------------------
FOLLOW_MAX_LINEAR_SPEED = 0.40      # m/s hard ceiling for linear.x. 10-20 operator: x2 (was 0.20).
                                    # 0.10 on the first live run (2026-09-30);
                                    # doubled the same day on operator request
                                    # ("too slow"). Next step 0.25 after gates.
FOLLOW_TARGET_DIST_DEFAULT = 1.5    # m from base_link (= 1.1 m from the body)
FOLLOW_TARGET_DIST_MIN = 1.1        # launch arg may not go below this: must
                                    # stay outside PROX_STOP_DIST + deadband
FOLLOW_TARGET_DIST_MAX = 3.0
FOLLOW_DIST_DEADBAND = 0.05         # |dist - target| under this -> linear.x 0
FOLLOW_KV_DEFAULT = 1.0             # linear.x = KV * (dist - target)  [1/s]  (10-20: x2, was 0.5)
FOLLOW_SLEW_PER_TICK = 0.04         # m/s change per 20 Hz tick (= 0.8 m/s^2; 10-20: x2, was 0.02)
FOLLOW_MAX_DIST = 7.0               # keep following out to ~7 m (operator,
                                    # 2026-09-30; was 4.0). Beyond: drive 0,
                                    # rotation tracking continues.
FOLLOW_DIST_STALE_SEC = 1.0         # no fresh distance -> linear.x decays to 0
FOLLOW_DETECTION_STALE_SEC = 0.5    # locked person unseen -> linear.x decays to 0

SCAN_TOPIC = '/scan'                # dual_laser_merger output, frame base_link
SCAN_WATCHDOG_SEC = 1.0             # /scan silent this long while following -> fault
LIDAR_WINDOW_HALF_RAD = math.radians(5.0)   # beams around the camera bearing
LIDAR_PERCENTILE = 0.2              # low quantile = nearest cluster (the legs)
LIDAR_MIN_VALID_BEAMS = 3
CAM_SCAN_MAX_SKEW_SEC = 0.15        # camera frame vs scan age

# Camera (2026-10-14, 1091/1116 unified). The ZED driver settings are the
# robots' own and are NOT touched: 1091 publishes 672x376 (VGA), 1116 1280x720
# (HD720). This code brings both to one WORKING width before YOLO (local and
# server), so detection cost, 5G upload and bbox pixels are the same on both.
# Intrinsics are read live from CAMERA_INFO_TOPIC and scaled to the working
# width (lidar_follow.scale_intrinsics) -- no per-robot numbers in the code.
CAMERA_INFO_TOPIC = '/zed/zed_node/left/camera_info'
WORK_WIDTH = 672                    # px; 1091 native, 1116 downscaled x0.525
REMOTE_JPEG_QUALITY = 85            # re-encode quality when a frame is downscaled for the server
# Fallback only until the first camera_info arrives (1091 VGA values, 672 wide).
CAM_FX = 364.07
CAM_CX = 333.24
CAM_FALLBACK_WIDTH = 672
HEAD_YAW_MAX_FOR_FOLLOW_RAD = math.radians(10.0)   # head turned more -> no drive

# Person distance by lidar CLUSTER <-> bbox (2026-10-14, senior's method; see
# lidar_follow.associate_person). The old +-5 deg window (LIDAR_* above) is the
# fallback whenever no cluster matches, and the whole method can be chosen with
# --dist-method window|cluster.
DIST_METHOD_DEFAULT = 'cluster'

# Scenario 3 (2026-10-14): two robots, one area each, handover decided by
# s3_coord on smc3 (/home/s3). With --coord the scanner drives ONLY while the
# coordinator says "track"; otherwise it publishes nothing (Nav2 patrols) and
# just reports the people it sees. Watchdogs / proximity stop / escape are
# unchanged while it drives.
S3_COORD_DEFAULT = 'http://172.16.4.10:8190'
S3_LINK_HZ = 5.0                    # report + command rate
S3_LINK_TIMEOUT_SEC = 2.0           # no answer this long -> passive (the local proximity stop keeps working meanwhile)
S3_REQUEST_TIMEOUT_SEC = 1.0       # one slow 5G request is not a lost link
# 2026-10-16 scenario 3 tracking
S3_RELOCK_SEC = 1.5                 # s: a new tracker id this soon after the locked one vanished ...
S3_RELOCK_IOU = 0.30                # ... overlapping the last locked box this much, or
S3_RELOCK_CENTER_FRAC = 0.12        # ... centre within this fraction of the image width (and similar height)
S3_SEARCH_SPEED = 0.10              # rad/s: lost / handed over -> turn toward the coordinator's hint, once
S3_SEARCH_DEADBAND_DEG = 20.0       # hint within this bearing -> do not turn at all
S3_OVERLAY_TOPIC = '/yolo_s3/overlay'   # 2026-10-16: base_scanner -> live_view boxes (display only)
S3_HINT_GATE = 1.5                  # m: with a handover hint, only a person this close to it may be locked
S3_REPORT_FRESH_SEC = 0.7           # older detections are not reported
S3_ZERO_BURST = 5                   # zero Twists when handing the wheels back
# Camera pose from the robot's own URDF (ffw_sg2_follower, read from
# robot_state_publisher on 1091 and 1116 2026-10-14 -- identical on both).
# The ZED driver publishes frames named zed_* while the URDF has zedm_*, so the
# TF tree is NOT connected; we do the forward kinematics ourselves from these
# numbers plus /joint_states (lift_joint, head_joint1, head_joint2).
URDF_ARM_BASE_XYZ = (-0.0199, 0.0, 1.4316)        # lift_joint origin (prismatic z)
URDF_HEAD1_XYZ = (0.049483, 0.0, 0.102130)         # head_joint1 (pitch, axis y)
URDF_HEAD2_XYZ = (0.040, 0.0, 0.054)               # head_joint2 (yaw, axis z)
URDF_CAM_XYZ = (0.0238122, -0.00651797 + 0.0315,   # zedm_joint + camera_center + left camera
                -0.0242094 + 0.01325)
URDF_OPTICAL_RPY = (-math.pi / 2.0, 0.0, -math.pi / 2.0)
LIDAR_PLANE_Z = 0.34432                            # lidar_l/r_joint z (merged /scan plane)
CLUSTER_HALF_RAD = math.radians(90.0)              # only the front half is clustered
CLUSTER_JUMP_ABS = 0.12             # m   range jump that starts a new object ...
CLUSTER_JUMP_REL = 0.05             #     ... or 5 % of the range, whichever is larger
CLUSTER_MAX_GAP = 1                 # invalid beams tolerated inside one object
CLUSTER_MIN_POINTS = 2              # a leg at 7 m is ~2-3 beams
CLUSTER_MAX_WIDTH = 0.80            # m   wider = wall/table, never a person
CLUSTER_MIN_INSIDE = 0.5            # share of an object's columns inside the bbox
CLUSTER_MARGIN_PX = 8.0             # bbox widened by this (working-width pixels)
CLUSTER_GATE = 0.70                 # m   a tracked person moves at most this between matches
CLUSTER_PREV_MAX_AGE_SEC = 1.0      # older previous position -> pick afresh (nearest)
CLUSTER_MERGE_DIST = 0.45           # m   other leg of the same person

# Proximity stop. "60 cm" is measured from the robot BODY EDGE (operator
# decision 2026-09-30); /scan ranges are from base_link, so add the footprint
# radius (0.40 m, same as the Nav2 footprint in WMC).
ROBOT_RADIUS = 0.40
PROX_STOP_EDGE_DIST = 0.60
PROX_STOP_DIST = ROBOT_RADIUS + PROX_STOP_EDGE_DIST      # 1.00 m from base_link
PROX_RELEASE_DIST = PROX_STOP_DIST + 0.15                # hysteresis
PROX_RELEASE_HOLD_SEC = 1.0                              # clear this long to resume
# 2026-10-19 (operator): while only turning in place (SCANNING / WAIT_CAMERA)
# nothing is driven into, so only something about to touch the body stops it;
# the full PROX_STOP_DIST applies whenever the robot may drive forward.
ROTATE_PROX_STOP_DIST = ROBOT_RADIUS + 0.10              # 0.50 m from base_link
ROTATE_PROX_RELEASE_DIST = ROTATE_PROX_STOP_DIST + 0.15  # 0.65 m
PROX_SECTOR_HALF_RAD = math.radians(45.0)                # 10-19 operator: front +-45 deg only (was +-90)
PROX_MIN_BEAMS = 2                  # adjacent beams under the limit to count
PROX_MIN_RANGE_VALID = 0.15         # shorter returns are the robot itself / noise
PROX_SELF_HIT_MASKS_RAD = ()        # ((from, to), ...) fill from the L0 lidar probe

# ---------------------------------------------------------------------------
# Obstacle ESCAPE (2026-10-12, operator request). Before this, a proximity hit
# on a wall held the robot forever (the wall never "clears"). Now, if the hold
# lasts ESCAPE_TRIGGER_SEC and the nearest object is NOT the locked person,
# the robot backs off, turns away and drives on a little, then returns to
# what it was doing. A person inside the stop distance is still just waited
# out (that behaviour was already right).
#
#   1 BACKUP   linear.x = -ESCAPE_BACK_SPEED until ESCAPE_BACK_DIST travelled.
#              2026-10-19: skipped (straight to TURN) when the rear is closer
#              than ESCAPE_REAR_CLEAR_DIST, and cut short when it closes.
#   2 TURN     in place at ESCAPE_TURN_SPEED to a heading picked from the
#              WHOLE front 180 deg (see ESCAPE_HEADING_STEP_DEG): preferred
#              side = lidar_follow.choose_escape_turn (away from the obstacle
#              side, i.e. the way the robot was already slanting; head-on ->
#              the more open side); if that side has no open heading, the
#              other side; nothing open -> hold.
#   3 ADVANCE  straight at ESCAPE_ADVANCE_SPEED for ESCAPE_ADVANCE_DIST with
#              the normal forward proximity stop active.
#
# Throughout: anything within ESCAPE_BODY_CLEAR_DIST of base_link in the
# FRONT 180 deg aborts the escape (back to the plain hold). At most
# ESCAPE_MAX_ATTEMPTS per ESCAPE_WINDOW_SEC; after that the robot just holds,
# as before. Reverse exists ONLY here: every other caller still has
# reverse rejected by check_linear_speed().
# ---------------------------------------------------------------------------
ESCAPE_TRIGGER_SEC = 0.5            # proximity hold this long on a non-person -> escape
                                    # (2026-10-19 operator: escape right after the stop, was 2.0)
ESCAPE_PERSON_ANGLE_TOL_RAD = math.radians(15.0)   # prox hit within this of the person bearing
ESCAPE_PERSON_DIST_TOL = 0.35       # ... and this close to the person distance = "it is the person"
ESCAPE_PERSON_RECENT_SEC = 2.0      # person seen this recently still counts: up close the
                                    # bbox gets cut off and YOLO can miss a few frames
ESCAPE_BACK_SPEED = 0.10            # m/s reverse (hard ceiling: ESCAPE_MAX_REVERSE_SPEED; 10-19: was 0.08)
ESCAPE_MAX_REVERSE_SPEED = 0.10     # m/s -- reverse can never exceed this
ESCAPE_BACK_DIST = 0.25             # m (10-19: was 0.40)
ESCAPE_REAR_HALF_RAD = math.radians(60.0)          # rear check: 180 +- 60 deg
ESCAPE_REAR_CLEAR_DIST = ROBOT_RADIUS + 0.30       # 0.70 m from base_link (0.30 m behind the body)
# 2026-10-19 (operator): the rear IS checked now. Rear closer than this at the
# start -> no BACKUP, turn in place instead; it closes during BACKUP -> stop
# backing and turn.
ESCAPE_TURN_SPEED = 0.20            # rad/s (<= MAX_ANGULAR_SPEED; 10-19: was 0.15)
ESCAPE_TURN_MIN_DEG = 25.0
ESCAPE_TURN_MAX_DEG = 90.0          # front 180 deg only (operator, 2026-10-12)
# Heading search (operator, 2026-10-12): after BACKUP, every heading in the
# front 180 deg (step ESCAPE_HEADING_STEP_DEG) gets a body-wide corridor
# (+-ESCAPE_CORRIDOR_HALF); "open" = ESCAPE_FRONT_CLEAR_DIST free along it.
# 1st: open heading on the preferred side closest to the original course,
# 2nd: the other side, else hold. lidar_follow.choose_escape_heading.
ESCAPE_HEADING_STEP_DEG = 5.0
ESCAPE_PERP_TOL_RAD = math.radians(10.0)           # |obstacle angle| <= this = head-on
ESCAPE_SIDE_CENTRE_RAD = math.radians(60.0)        # left/right openness sectors: +-60 deg ...
ESCAPE_SIDE_HALF_RAD = math.radians(40.0)          # ... +-40 deg wide (20..100 deg)
ESCAPE_SIDE_CAP = 3.0               # m, openness score cap
ESCAPE_SIDE_MARGIN = 0.15           # m, "clearly more open"
ESCAPE_FRONT_HALF_RAD = math.radians(25.0)
ESCAPE_FRONT_CLEAR_DIST = PROX_RELEASE_DIST + 0.35  # 1.50 m from base_link
ESCAPE_ADVANCE_SPEED = 0.15         # m/s (10-19: was 0.10)
ESCAPE_ADVANCE_DIST = 0.40          # m (10-19: was 0.60)
ESCAPE_CORRIDOR_HALF = ROBOT_RADIUS + 0.15         # 0.55 m: ADVANCE checks the swept corridor,
ESCAPE_CORRIDOR_LEN = PROX_STOP_DIST               # 1.00 m ahead (not the +-90 deg half-plane)
ESCAPE_BODY_CLEAR_DIST = ROBOT_RADIUS + 0.08       # 0.48 m in the front half -> abort
# Operator decision 2026-10-12: obstacle checks use the FRONT 180 deg only and
# BACKUP always runs without looking behind (the test course keeps the space
# behind the robot clear). 2026-10-19: ESCAPE_REAR_CLEAR_DIST is enforced for BACKUP.
ESCAPE_BODY_HALF_RAD = math.radians(90.0)
ESCAPE_PHASE_TIMEOUT_SEC = 15.0     # any single phase longer than this -> abort
# The robot's own body in the merged /scan (measured 2026-10-12, 60 scans each):
#   1116: -160..-155 deg and +157..+161 deg at 0.27-0.28 m
#   1091: -160..-157 deg and +159..+171 deg at 0.28-0.31 m
# Beams in these angle bands at or below the range cap are ignored by the
# escape checks only (the forward proximity stop never looks back there).
# Anything farther in the same direction is still treated as an obstacle.
ESCAPE_SELF_HIT_ZONES = (
    (math.radians(-162.0), math.radians(-153.0), 0.33),
    (math.radians(153.0), math.radians(173.0), 0.33),
)
ESCAPE_MAX_ATTEMPTS = 6             # 2026-10-19: was 3 (a failed escape retries)
ESCAPE_WINDOW_SEC = 60.0

# Odometry yaw filter (2026-09-30). The controller's feedback odometry is
# unreliable while the steering pivots re-align (hundreds of deg/s reported
# with the base still). Steps above ODOM_MAX_STEP_RAD per message are dropped,
# and no yaw is accumulated while any steering joint turns faster than
# STEER_MOVING_RAD_S. The open-loop estimator keeps guarding meanwhile.
ODOM_MAX_STEP_RAD = 0.03            # per 100 Hz message = 3 rad/s equivalent
STEER_MOVING_RAD_S = 0.5
STEER_JOINTS = ('left_wheel_steer', 'right_wheel_steer', 'rear_wheel_steer')

# ---------------------------------------------------------------------------
# Remote detector (phase 3, 2026-10-01): YOLO on smc3gh200 over the 5G path.
# The robot is the HTTP client (like the GR00T bridge); the server never
# connects to the robot. Lidar distance, proximity stop and all control stay
# on the robot. If the server is unreachable the robot falls back to local
# YOLO (--detector auto) -- and the 0.5 s detection-staleness gate already
# zeroes linear.x while no detections arrive.
# ---------------------------------------------------------------------------
REMOTE_SERVER_DEFAULT = 'http://172.16.4.10:8011'
REMOTE_IMAGE_TOPIC = '/zed/zed_node/left/image_rect_color/compressed'  # ~46 KB JPEG @ 30 Hz
REMOTE_SEND_HZ = 30.0            # send cap = camera rate; with REMOTE_INFLIGHT requests
                                 # overlapping, throughput is bounded by the server
                                 # (~30 FPS) and the uplink (30 x 48 KB ~= 11.5 Mbps < 16)
REMOTE_INFLIGHT = 3              # requests in flight at once (pipelining, 2026-10-01).
                                 # 1 = the old serial behaviour (~12 FPS at 80 ms RTT)
REMOTE_TIMEOUT_SEC = 0.40        # per request (RTT ~20 ms + infer ~10 ms normally)
REMOTE_OUTAGE_SEC = 1.0          # continuous failures before switching to local
REMOTE_RECOVER_AFTER_OK = 3      # consecutive good probes needed to switch back
REMOTE_MIN_LOCAL_SEC = 5.0       # stay local at least this long (no flapping)
REMOTE_PROBE_SEC = 1.0           # while local, probe the server this often


class SafetyViolation(RuntimeError):
    """Raised instead of ever emitting an out-of-envelope Twist."""


def clamp_track_speed(w):
    """Clamp a tracking correction to the tracking ceiling.

    Tracking is fine adjustment, so it gets a tighter ceiling than scanning.
    The result still passes through check_angular_speed() before publishing.
    """
    w = float(w)
    if not math.isfinite(w):
        raise SafetyViolation(f'non-finite tracking speed: {w!r}')
    return max(-TRACK_MAX_ANGULAR_SPEED, min(TRACK_MAX_ANGULAR_SPEED, w))


def check_linear_speed(v, allow_reverse=False):
    """Reject reverse and anything above the following ceiling.

    allow_reverse=True is used ONLY by the obstacle-escape BACKUP phase, and
    even then reverse is capped at ESCAPE_MAX_REVERSE_SPEED.
    """
    v = float(v)
    if not math.isfinite(v):
        raise SafetyViolation(f'non-finite linear speed: {v!r}')
    if v < -1e-9:
        if not allow_reverse:
            raise SafetyViolation(f'linear speed {v:+.3f} m/s: reverse is not allowed')
        if v < -ESCAPE_MAX_REVERSE_SPEED - 1e-9:
            raise SafetyViolation(
                f'reverse speed {v:+.3f} m/s exceeds escape limit '
                f'-{ESCAPE_MAX_REVERSE_SPEED:.3f} m/s')
    if v > FOLLOW_MAX_LINEAR_SPEED + 1e-9:
        raise SafetyViolation(
            f'linear speed {v:+.3f} m/s exceeds hard limit '
            f'{FOLLOW_MAX_LINEAR_SPEED:.3f} m/s')
    return v


def clamp_follow_speed(v):
    """Clamp a following correction to [0, FOLLOW_MAX_LINEAR_SPEED]."""
    v = float(v)
    if not math.isfinite(v):
        raise SafetyViolation(f'non-finite follow speed: {v!r}')
    return max(0.0, min(FOLLOW_MAX_LINEAR_SPEED, v))


def check_angular_speed(w):
    """Reject any angular speed above the hard ceiling."""
    w = float(w)
    if not math.isfinite(w):
        raise SafetyViolation(f'non-finite angular speed: {w!r}')
    if abs(w) > MAX_ANGULAR_SPEED + 1e-9:
        raise SafetyViolation(
            f'angular speed {w:+.3f} rad/s exceeds hard limit '
            f'+-{MAX_ANGULAR_SPEED:.3f} rad/s')
    return w


def check_accumulated(angle_rad):
    """True if the accumulated rotation is still inside the envelope."""
    return abs(float(angle_rad)) <= HARD_LIMIT_RAD + 1e-9


def make_twist(angular_z, linear_x=0.0, allow_reverse=False):
    """Build the ONLY kind of Twist this node is allowed to emit.

    angular.z: bounded rotation. linear.x: bounded FORWARD drive (phase 2,
    default 0 so every pre-existing caller still gets pure rotation); a small
    bounded reverse only with allow_reverse=True (obstacle escape BACKUP).
    linear.y/z and angular.x/y are hard-zeroed here rather than at the call
    site, so no caller can ever introduce sideways or vertical motion.
    """
    w = check_angular_speed(angular_z)
    v = check_linear_speed(linear_x, allow_reverse)
    t = Twist()
    t.linear.x = v
    t.linear.y = 0.0
    t.linear.z = 0.0
    t.angular.x = 0.0
    t.angular.y = 0.0
    t.angular.z = w
    return t


def make_stop_twist():
    """An all-zero Twist. Published STOP_REPEAT_COUNT times on every stop."""
    return make_twist(0.0)


def check_twist(t, allow_reverse=False):
    """Final gate. Every Twist passes through here before it is published."""
    for name, v in (('linear.y', t.linear.y), ('linear.z', t.linear.z),
                    ('angular.x', t.angular.x), ('angular.y', t.angular.y)):
        if abs(float(v)) > 1e-12:
            raise SafetyViolation(
                f'{name}={v} must be exactly 0 -- forward drive and yaw only')
    check_linear_speed(t.linear.x, allow_reverse)
    check_angular_speed(t.angular.z)
    return t


def describe():
    return (
        'BASE SAFETY ENVELOPE (hard-coded, not overridable)\n'
        f'  rotation mechanism : {BASE_CONTROLLER} via {CMD_VEL_TOPIC} '
        f'({CMD_VEL_TYPE}, no remap -- verified live)\n'
        f'  max angular speed  : {MAX_ANGULAR_SPEED:.2f} rad/s '
        f'(commanding {SCAN_ANGULAR_SPEED:.2f})\n'
        f'  linear.x           : 0 .. {FOLLOW_MAX_LINEAR_SPEED:.2f} m/s forward only '
        f'(only while --follow); linear.y/z hard-zeroed\n'
        f'  scan limit         : +-{HARD_LIMIT_DEG:.1f} deg from the scan\n'
        f'                       reference (re-zeroed each time a tracked\n'
        f'                       person is lost). TRACKING is NOT bounded\n'
        f'                       by it -- only by the {TRACK_MAX_DURATION_SEC:.0f}s tracking limit\n'
        f'  scan turnaround    : +-{SCAN_AMPLITUDE_DEG:.1f} deg '
        f'({HARD_LIMIT_DEG - SCAN_AMPLITUDE_DEG:.0f} deg margin)\n'
        f'  cmd_vel rate       : {CMD_PUBLISH_HZ:.0f} Hz '
        f'(controller cmd_vel_timeout = 1.0 s dead-man)\n'
        f'  stop               : {STOP_REPEAT_COUNT} consecutive zero Twists\n'
        f'  camera watchdog    : {CAMERA_WATCHDOG_SEC:.1f} s\n'
        f'  odom watchdog      : {ODOM_WATCHDOG_SEC:.1f} s\n'
        f'  preflight required : {" + ".join(REQUIRED_HARDWARE_COMPONENTS)} '
        f'active AND {REQUIRED_CONTROLLER} active\n'
        + (f'  absolute timeout   : {ABSOLUTE_TIMEOUT_SEC:.0f} s\n'
           if ABSOLUTE_TIMEOUT_SEC else
           '  absolute timeout   : *** DISABLED -- NO TIME BOUND ***\n'
           '                       run ends only on: person hold, camera\n'
           '                       watchdog, odom watchdog, or SIGINT\n')
        + f'  resume after       : person absent {RESUME_AFTER_CLEAR_SEC:.1f} s '
          f'-> scanning restarts\n'
        + f'  stop proof         : full stop held {STOP_CONFIRM_SEC:.1f} s '
          f'before tracking begins\n'
        + f'  tracking           : Kp {TRACK_KP_DEFAULT:.2f}, sign '
          f'{TRACK_SIGN:+.0f}, deadband {TRACK_DEADBAND:.2f}, '
          f'max {TRACK_MAX_ANGULAR_SPEED:.2f} rad/s\n'
        + f'                       slew {TRACK_SLEW_PER_TICK:.2f} rad/s/tick, '
          f'err avg over {TRACK_ERR_WINDOW} frames, '
          f'max {TRACK_MAX_DURATION_SEC:.0f} s\n'
        f'  stop after         : {CONSECUTIVE_HITS_TO_STOP} consecutive person '
        f'frames (class {PERSON_CLASS_ID}, conf >= {CONF_THRESHOLD})\n'
        + f'  following          : target {FOLLOW_TARGET_DIST_DEFAULT:.2f} m '
          f'+-{FOLLOW_DIST_DEADBAND:.2f}, Kv {FOLLOW_KV_DEFAULT:.2f}, '
          f'vmax {FOLLOW_MAX_LINEAR_SPEED:.2f} m/s, slew {FOLLOW_SLEW_PER_TICK:.2f}/tick, '
          f'no reverse; lidar window +-{math.degrees(LIDAR_WINDOW_HALF_RAD):.0f} deg '
          f'q{LIDAR_PERCENTILE:.1f}\n'
        + f'  PROXIMITY STOP     : anything < {PROX_STOP_DIST:.2f} m from base_link '
          f'(= {PROX_STOP_EDGE_DIST:.2f} m from body edge, radius {ROBOT_RADIUS:.2f}) '
          f'in +-{math.degrees(PROX_SECTOR_HALF_RAD):.0f} deg, {PROX_MIN_BEAMS} adjacent beams '
          f'-> FULL STOP; resume after >= {PROX_RELEASE_DIST:.2f} m for '
          f'{PROX_RELEASE_HOLD_SEC:.1f} s\n'
        + f'  OBSTACLE ESCAPE    : non-person hold >= {ESCAPE_TRIGGER_SEC:.1f} s -> '
          f'back {ESCAPE_BACK_DIST:.2f} m @ {ESCAPE_BACK_SPEED:.2f} m/s (rear >= {ESCAPE_REAR_CLEAR_DIST:.2f} m, '
          f'else turn in place), '
          f'turn {ESCAPE_TURN_MIN_DEG:.0f}..'
          f'{ESCAPE_TURN_MAX_DEG:.0f} deg @ {ESCAPE_TURN_SPEED:.2f} rad/s, advance '
          f'{ESCAPE_ADVANCE_DIST:.2f} m @ {ESCAPE_ADVANCE_SPEED:.2f} m/s; '
          f'max {ESCAPE_MAX_ATTEMPTS}/{ESCAPE_WINDOW_SEC:.0f} s, front-half clear '
          f'{ESCAPE_BODY_CLEAR_DIST:.2f} m\n'
        + f'  scan watchdog      : {SCAN_WATCHDOG_SEC:.1f} s (while following)\n'
        '  NOTE: controller has enabled_speed_limits=false -- it will NOT\n'
        '        clamp us. These constants are the only limiter.'
    )
