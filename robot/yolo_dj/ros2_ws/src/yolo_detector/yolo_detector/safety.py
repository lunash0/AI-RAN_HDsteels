#!/usr/bin/env python3
"""Hard-coded safety limits for the AI Worker person-scanning task.

Every number here comes from GOAL.md or from the robot's own URDF.  They are
module-level constants on purpose: they must NOT be overridable by a ROS
parameter, a launch argument or a command-line flag.  Anything that wants to
move the robot has to go through :func:`clamp_yaw` and :func:`check_speed`.

Where the numbers come from
---------------------------
GOAL.md
    * max angular velocity 0.3 rad/s
    * joint software limit +-90 deg, never *generate* a command beyond it
    * camera watchdog 1.0 s
    * absolute run timeout 600 s
    * 3 consecutive person frames before stopping
    * class 0 (person), conf >= 0.5

Robot URDF (read-only, verified -- not guessed):
    /root/ros2_ws/install/ffw_description/share/ffw_description/urdf/
        ffw_sg2_rev1_follower/ffw_sg2_follower.urdf

        <joint name="head_joint2" type="revolute">
          <axis xyz="0 0 1"/>                        <- yaw / pan
          <limit effort="1000" lower="-0.35" upper="0.35" velocity="4.8"/>
        </joint>

    head_joint2 is the pan axis, and its mechanical range is only
    +-0.35 rad = +-20.05 deg.

    head_joint1 is <axis xyz="0 1 0"> = pitch.  We never command it.

*** The +-90 deg scan described in GOAL.md is physically impossible on this
*** head.  GOAL.md phrases +-90 deg as a ceiling ("never generate a command
*** beyond it"), not as a target that must be reached, so the conservative
*** reading -- and the one implemented here -- is to take the MINIMUM of the
*** GOAL ceiling and the real URDF limit, then apply a further safety margin.
"""

import math

# ---------------------------------------------------------------------------
# Joint identity (verified from ffw_*_follower_ai_hardware_controller.yaml)
# ---------------------------------------------------------------------------
HEAD_CONTROLLER = 'head_controller'
HEAD_YAW_JOINT = 'head_joint2'      # axis 0 0 1  -> pan / left-right
HEAD_PITCH_JOINT = 'head_joint1'    # axis 0 1 0  -> tilt. NEVER commanded.

# The JointTrajectoryController action.  We deliberately use the ACTION and not
# the `joint_trajectory` topic, because ffw_sg2_follower_ai.launch.py remaps
#   /head_controller/joint_trajectory
#     -> /leader/joystick_controller_left/joint_trajectory
# so the topic belongs to the leader-arm teleop path.  The action is not
# remapped, and it additionally gives us cancel(), which is what makes an
# immediate stop possible.
HEAD_ACTION = '/head_controller/follow_joint_trajectory'

# ---------------------------------------------------------------------------
# Angular limits
# ---------------------------------------------------------------------------
GOAL_CEILING_RAD = math.radians(90.0)   # GOAL.md: never exceed +-90 deg
URDF_YAW_LOWER_RAD = -0.35              # ffw_sg2_follower.urdf, head_joint2
URDF_YAW_UPPER_RAD = 0.35
SAFETY_MARGIN = 0.90                    # stay 10% inside the mechanical stop

# The effective limit is the tightest of everything we know.
MAX_YAW_RAD = min(
    GOAL_CEILING_RAD,
    min(abs(URDF_YAW_LOWER_RAD), abs(URDF_YAW_UPPER_RAD)) * SAFETY_MARGIN,
)
MIN_YAW_RAD = -MAX_YAW_RAD

# ---------------------------------------------------------------------------
# Speed
# ---------------------------------------------------------------------------
MAX_ANGULAR_SPEED = 0.30        # GOAL.md absolute ceiling [rad/s]
SCAN_ANGULAR_SPEED = 0.25       # what we actually use, deliberately under it

# ---------------------------------------------------------------------------
# Timing / detection
# ---------------------------------------------------------------------------
CAMERA_WATCHDOG_SEC = 1.0       # no frame for this long -> stop
ABSOLUTE_TIMEOUT_SEC = 600.0    # whole run
CONSECUTIVE_HITS_TO_STOP = 3    # avoid stopping on a single false positive
PERSON_CLASS_ID = 0             # COCO 'person'
CONF_THRESHOLD = 0.50


class SafetyViolation(RuntimeError):
    """Raised instead of ever emitting an out-of-envelope command."""


def clamp_yaw(value_rad: float) -> float:
    """Clamp a yaw setpoint into the verified-safe envelope."""
    return max(MIN_YAW_RAD, min(MAX_YAW_RAD, float(value_rad)))


def assert_yaw_ok(value_rad: float) -> float:
    """Final gate. Every command passes through here before it is published.

    We clamp *and* verify.  If anything ever tries to command outside the
    envelope we raise rather than silently saturate, because a silent
    saturation would hide a logic bug that could matter on real hardware.
    """
    v = float(value_rad)
    if not math.isfinite(v):
        raise SafetyViolation(f'non-finite yaw command: {v!r}')
    if v < MIN_YAW_RAD - 1e-9 or v > MAX_YAW_RAD + 1e-9:
        raise SafetyViolation(
            f'yaw command {v:.4f} rad ({math.degrees(v):.2f} deg) outside '
            f'safe envelope [{MIN_YAW_RAD:.4f}, {MAX_YAW_RAD:.4f}] rad '
            f'([{math.degrees(MIN_YAW_RAD):.2f}, '
            f'{math.degrees(MAX_YAW_RAD):.2f}] deg)')
    return v


def check_speed(speed_rad_s: float) -> float:
    """Reject any scan speed above the GOAL.md ceiling."""
    s = float(speed_rad_s)
    if not math.isfinite(s) or s <= 0.0:
        raise SafetyViolation(f'invalid angular speed: {s!r}')
    if s > MAX_ANGULAR_SPEED + 1e-9:
        raise SafetyViolation(
            f'angular speed {s:.3f} rad/s exceeds hard limit '
            f'{MAX_ANGULAR_SPEED:.3f} rad/s')
    return s


def describe() -> str:
    """One-shot human-readable dump, printed at node start-up."""
    return (
        'SAFETY ENVELOPE (hard-coded)\n'
        f'  rotation mechanism : {HEAD_CONTROLLER} / {HEAD_YAW_JOINT} '
        '(head yaw)  [priority 1 = head joint]\n'
        f'  command path       : {HEAD_ACTION} (action, not the remapped topic)\n'
        f'  GOAL.md ceiling    : +-{math.degrees(GOAL_CEILING_RAD):.1f} deg\n'
        f'  URDF head_joint2   : [{URDF_YAW_LOWER_RAD:+.3f}, '
        f'{URDF_YAW_UPPER_RAD:+.3f}] rad '
        f'(+-{math.degrees(URDF_YAW_UPPER_RAD):.2f} deg)\n'
        f'  safety margin      : {SAFETY_MARGIN:.0%}\n'
        f'  => EFFECTIVE limit : +-{MAX_YAW_RAD:.4f} rad '
        f'(+-{math.degrees(MAX_YAW_RAD):.2f} deg)\n'
        f'  max angular speed  : {MAX_ANGULAR_SPEED:.2f} rad/s '
        f'(scanning at {SCAN_ANGULAR_SPEED:.2f})\n'
        f'  camera watchdog    : {CAMERA_WATCHDOG_SEC:.1f} s\n'
        f'  absolute timeout   : {ABSOLUTE_TIMEOUT_SEC:.0f} s\n'
        f'  stop after         : {CONSECUTIVE_HITS_TO_STOP} consecutive '
        f'person frames (class {PERSON_CLASS_ID}, conf >= {CONF_THRESHOLD})\n'
        '  base driving       : NOT IMPLEMENTED ON PURPOSE (see module doc)'
    )
