import sys, math, time
sys.path.insert(0, '/workspace/ros2_ws/src/yolo_detector')
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from yolo_detector import lidar_follow as LF, base_safety as S
rclpy.init(); n = Node('probe_escape_view'); msgs = []
n.create_subscription(LaserScan, '/scan', lambda m: msgs.append(m), qos_profile_sensor_data)
t = time.time()
while len(msgs) < 10 and time.time() - t < 8:
    rclpy.spin_once(n, timeout_sec=0.2)
for m in msgs[-3:]:
    rmin = max(m.range_min, S.PROX_MIN_RANGE_VALID); a0, inc, r = m.angle_min, m.angle_increment, m.ranges
    Z = S.ESCAPE_SELF_HIT_ZONES
    rear = LF.sector_min(r, a0, inc, math.pi, S.ESCAPE_REAR_HALF_RAD, rmin, 2, ignore=Z)
    body = LF.sector_min(r, a0, inc, 0.0, S.ESCAPE_BODY_HALF_RAD, rmin, 2, ignore=Z)
    front = LF.sector_min(r, a0, inc, 0.0, S.ESCAPE_FRONT_HALF_RAD, rmin, 2, r_cap=20.0, ignore=Z)
    L = LF.sector_free_score(r, a0, inc, S.ESCAPE_SIDE_CENTRE_RAD, S.ESCAPE_SIDE_HALF_RAD, rmin, S.ESCAPE_SIDE_CAP, ignore=Z)
    R = LF.sector_free_score(r, a0, inc, -S.ESCAPE_SIDE_CENTRE_RAD, S.ESCAPE_SIDE_HALF_RAD, rmin, S.ESCAPE_SIDE_CAP, ignore=Z)
    print(f'rear {rear:.2f} (not checked) | front-half body {body:.2f} (need >= {S.ESCAPE_BODY_CLEAR_DIST:.2f}) | front {front:.2f} | open L {L:.2f} R {R:.2f}')
m = msgs[-1]; rmin = max(m.range_min, S.PROX_MIN_RANGE_VALID)
cl = LF.heading_clearances(m.ranges, m.angle_min, m.angle_increment, rmin, S.ESCAPE_CORRIDOR_HALF,
                           math.radians(S.ESCAPE_TURN_MAX_DEG), math.radians(S.ESCAPE_HEADING_STEP_DEG),
                           ignore=S.ESCAPE_SELF_HIT_ZONES)
print('heading clearances:', ' '.join('%+d:%.1f' % (round(math.degrees(t)), c) for t, c in cl[::3]))
print('open:', LF.describe_open(cl, S.ESCAPE_FRONT_CLEAR_DIST))
for pref in (1, -1):
    print('preferred', 'LEFT ' if pref > 0 else 'RIGHT', '->', LF.choose_escape_heading(cl, pref, S.ESCAPE_FRONT_CLEAR_DIST, math.radians(S.ESCAPE_TURN_MIN_DEG))[1])
