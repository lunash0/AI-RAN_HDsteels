#!/usr/bin/env bash
# s3_steer_home.sh (2026-11-08, scenario 3 only)
# Align the three swerve steering modules to 0 rad -- the same sequence the ROBOTIS bringup runs at start
# (ffw_sg2_follower_ai.launch.py: swerve_steering_initial_position_controller -> home [0,0,0] -> swerve_drive_controller).
# Already within 0.05 rad -> does nothing. On any error swerve_drive_controller is re-activated.
# Run inside a ROS 2 Jazzy environment on the robot (ROS_DOMAIN_ID 30). Prints one final line: STEER_HOME <result>.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
INIT=swerve_steering_initial_position_controller
DRIVE=swerve_drive_controller
JOINTS='[left_wheel_steer, right_wheel_steer, rear_wheel_steer]'

steer() {   # prints "maxabs l r b" from one /joint_states message
  timeout 15 ros2 topic echo --once /joint_states 2>/dev/null | python3 -c '
import re, sys
t = sys.stdin.read()
n = re.search(r"name:\n((?:- .*\n)+)", t); p = re.search(r"position:\n((?:- .*\n)+)", t)
if not (n and p): print("nan"); sys.exit()
d = dict(zip([x[2:] for x in n.group(1).splitlines()], [float(x[2:]) for x in p.group(1).splitlines()]))
v = [d["left_wheel_steer"], d["right_wheel_steer"], d["rear_wheel_steer"]]
print("%.3f %.3f %.3f %.3f" % (max(abs(x) for x in v), *v))'
}
restore() { ros2 control switch_controllers --deactivate $INIT --activate $DRIVE >/dev/null 2>&1 || ros2 control switch_controllers --activate $DRIVE >/dev/null 2>&1; }

read -r MAX L R B <<<"$(steer)"
[[ "$MAX" == "nan" || -z "$MAX" ]] && { echo "STEER_HOME ERROR no /joint_states"; exit 1; }
echo "before: left $L right $R rear $B (max $MAX rad)"
if python3 -c "import sys; sys.exit(0 if $MAX < 0.05 else 1)"; then echo "STEER_HOME ALREADY_HOME"; exit 0; fi
DUR=$(python3 -c "print(max(4, int($MAX / 2.0) + 2))")      # <= ~2 rad/s, at least 4 s

# load + configure the init controller first (inactive claims nothing), then swap in ONE switch request so
# nothing can re-activate swerve_drive_controller in between (seen 11-08: re-activated 14 s after a plain deactivate)
ros2 control list_controllers 2>/dev/null | grep -q "^$INIT" ||   ros2 control load_controller $INIT >/dev/null || { echo "STEER_HOME ERROR load $INIT"; exit 1; }
ros2 control set_controller_state $INIT inactive >/dev/null 2>&1
trap 'restore' EXIT
ros2 control switch_controllers --deactivate $DRIVE --activate $INIT --strict >/dev/null || { echo "STEER_HOME ERROR switch to $INIT"; exit 1; }
timeout $((DUR + 15)) ros2 action send_goal /$INIT/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: $JOINTS, points: [{positions: [0.0, 0.0, 0.0], time_from_start: {sec: $DUR}}]}}" \
  2>&1 | grep -E "status|error_code" | tail -2
restore; trap - EXIT
ros2 control unload_controller $INIT >/dev/null 2>&1
ros2 control list_controllers 2>/dev/null | grep -q "^$DRIVE.*active" || { echo "STEER_HOME ERROR $DRIVE not active"; exit 1; }
read -r MAX L R B <<<"$(steer)"
echo "after: left $L right $R rear $B (max $MAX rad)"
if python3 -c "import sys; sys.exit(0 if $MAX < 0.1 else 1)"; then echo "STEER_HOME OK"; else echo "STEER_HOME ERROR still $MAX rad"; exit 1; fi
