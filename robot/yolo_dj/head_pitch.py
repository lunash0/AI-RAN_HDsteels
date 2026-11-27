#!/usr/bin/env python3
"""One-off head pitch adjustment. Commands head_joint1 ONLY.

This is a manual aiming aid, not part of base_scanner. It moves the head, so
every limit is hard-coded here and the target is clamped before anything is
sent.

head_joint1 (from ffw_sg2_follower.urdf):
    <axis xyz="0 1 0"/>                          pitch
    <limit lower="-0.2317" upper="0.6951" .../>  rad

head_joint2 (yaw) is deliberately NOT included in the goal.
head_controller has allow_partial_joints_goal: true, so commanding one joint
is legal and the other is held.
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectoryPoint

URDF_LOWER, URDF_UPPER = -0.2317, 0.6951
MARGIN = 0.90
LO, HI = URDF_LOWER * MARGIN, URDF_UPPER * MARGIN
MAX_SPEED = 0.10          # rad/s -- deliberately slow for a manual aim tweak

target = float(sys.argv[1])
if not math.isfinite(target):
    raise SystemExit('non-finite target')
clamped = max(LO, min(HI, target))
if abs(clamped - target) > 1e-9:
    print(f'target {target:+.4f} clamped to {clamped:+.4f} '
          f'(safe range [{LO:+.4f}, {HI:+.4f}])')

rclpy.init()
node = Node('head_pitch')
state = {}
node.create_subscription(
    JointTrajectoryControllerState, '/head_controller/controller_state',
    lambda m: state.setdefault('m', m), 10)

t0 = time.time()
while 'm' not in state and time.time() - t0 < 10:
    rclpy.spin_once(node, timeout_sec=0.2)
if 'm' not in state:
    raise SystemExit('no controller_state -- is head_controller active?')

names = list(state['m'].joint_names)
cur = state['m'].feedback.positions[names.index('head_joint1')]
print(f'current head_joint1 = {cur:+.4f} rad ({math.degrees(cur):+.2f} deg)')
print(f'target  head_joint1 = {clamped:+.4f} rad ({math.degrees(clamped):+.2f} deg)')

delta = abs(clamped - cur)
if delta < 1e-4:
    print('already there, nothing to do')
    raise SystemExit(0)
dur = max(2.0, delta / MAX_SPEED)
print(f'moving over {dur:.2f}s  ({delta / dur:.3f} rad/s)')

ac = ActionClient(node, FollowJointTrajectory,
                  '/head_controller/follow_joint_trajectory')
if not ac.wait_for_server(timeout_sec=10.0):
    raise SystemExit('action server not available')

goal = FollowJointTrajectory.Goal()
goal.trajectory.joint_names = ['head_joint1']      # yaw untouched
pt = JointTrajectoryPoint()
pt.positions = [clamped]
pt.velocities = [0.0]
pt.time_from_start = Duration(sec=int(dur), nanosec=int((dur % 1.0) * 1e9))
goal.trajectory.points = [pt]

fut = ac.send_goal_async(goal)
rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
handle = fut.result()
if handle is None or not handle.accepted:
    raise SystemExit('goal rejected')
print('goal accepted, executing...')

res = handle.get_result_async()
rclpy.spin_until_future_complete(node, res, timeout_sec=dur + 15.0)

deadline = time.time() + 3.0
while time.time() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
    state.pop('m', None)
    state.setdefault('m', state.get('m'))

state.clear()
t0 = time.time()
while 'm' not in state and time.time() - t0 < 5:
    rclpy.spin_once(node, timeout_sec=0.2)
if 'm' in state:
    now = state['m'].feedback.positions[names.index('head_joint1')]
    print(f'RESULT head_joint1 = {now:+.4f} rad ({math.degrees(now):+.2f} deg)')
rclpy.shutdown()
