"""Nav2 NavigateToPose sent straight to one robot's ROS domain (2026-10-16).

Why not the WMC's /api/nav/goal: scenario 3 now runs as a flow/skill inside the senior's WMC (:8080/:8081),
and that WMC refuses /api/nav/goal while its own mission (= our scenario-3 skill) is running. So the
coordinator talks to Nav2 itself. It only ever cancels the goals IT sent (never other clients' goals).

  nav = DirectNav(31, log)      # 1091
  nav.goal(x, y, yaw); nav.state -> 'idle' | 'sending' | 'active' | 'succeeded' | 'failed' | 'canceled'
  nav.cancel()
"""
import math
import threading


class DirectNav:
    def __init__(self, domain, log=None, frame='map'):
        import rclpy
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        self._NavigateToPose = NavigateToPose
        self.domain, self.frame = int(domain), frame
        self.log = log or (lambda *a: None)
        self._ctx = Context()
        rclpy.init(context=self._ctx, domain_id=self.domain)
        self._node = Node(f's3dj_coord_nav_{self.domain}', context=self._ctx)
        self._ac = ActionClient(self._node, NavigateToPose, 'navigate_to_pose')
        self._ex = SingleThreadedExecutor(context=self._ctx)
        self._ex.add_node(self._node)
        threading.Thread(target=self._ex.spin, name=f'nav{self.domain}', daemon=True).start()
        self._lock = threading.Lock()
        self._seq = 0
        self._handle = None
        self.state, self.error, self.goal_xy = 'idle', '', None

    def ready(self):
        return self._ac.server_is_ready()

    def goal(self, x, y, yaw):
        from geometry_msgs.msg import PoseStamped
        with self._lock:
            self._seq += 1
            seq = self._seq
            self.state, self.error, self.goal_xy = 'sending', '', (x, y)
        if not self._ac.server_is_ready():
            with self._lock:
                if seq == self._seq:
                    self.state, self.error = 'failed', 'Nav2 navigate_to_pose not available'
            return False
        ps = PoseStamped()
        ps.header.frame_id = self.frame                     # stamp 0 = latest TF (5G-delayed robot TF)
        ps.pose.position.x, ps.pose.position.y = float(x), float(y)
        ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        g = self._NavigateToPose.Goal()
        g.pose = ps
        fut = self._ac.send_goal_async(g)
        fut.add_done_callback(lambda f, s=seq: self._on_goal(f, s))
        return True

    def _on_goal(self, fut, seq):
        try:
            h = fut.result()
        except Exception as e:                       # noqa: BLE001
            with self._lock:
                if seq == self._seq:
                    self.state, self.error = 'failed', f'send failed: {e}'
            return
        with self._lock:
            stale = seq != self._seq
            if not stale:
                if not h.accepted:
                    self.state, self.error = 'failed', 'goal rejected'
                    return
                self._handle, self.state = h, 'active'
        if stale:                                    # superseded/cancelled while sending -> cancel it
            if h.accepted:
                h.cancel_goal_async()
            return
        h.get_result_async().add_done_callback(lambda f, s=seq: self._on_result(f, s))

    def _on_result(self, fut, seq):
        from action_msgs.msg import GoalStatus
        try:
            st = fut.result().status
        except Exception:                            # noqa: BLE001
            st = None
        with self._lock:
            if seq != self._seq:
                return
            self._handle = None
            self.state = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                          GoalStatus.STATUS_CANCELED: 'canceled'}.get(st, 'failed')

    def cancel(self):
        with self._lock:
            self._seq += 1
            h, self._handle = self._handle, None
            if self.state in ('sending', 'active'):
                self.state = 'canceled'
        if h is not None:
            h.cancel_goal_async()

    def busy(self):
        return self.state in ('sending', 'active')

    def publish_trajectory(self, topic, joint_names, positions, duration_s):
        """11-10 (③ 팔 차렷): 같은 도메인에 JointTrajectory 1점 -- 선배 WMC rosif.move_body 와 같은 모양
        (header.stamp 0 = 받는 즉시 시작, time_from_start = duration_s). 발행자는 토픽마다 한 번 만들어 둔다."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        import time
        with self._lock:
            pubs = self.__dict__.setdefault('_traj_pubs', {})
            pub = pubs.get(topic)
            if pub is None:
                pub = pubs[topic] = self._node.create_publisher(JointTrajectory, topic, 10)
        if pub.get_subscription_count() == 0:   # 브리지(받는 쪽)와 연결될 때까지 기다림 -- 첫 메시지가 사라지지 않게
            end = time.monotonic() + 3.0
            while pub.get_subscription_count() == 0 and time.monotonic() < end:
                time.sleep(0.05)
            if pub.get_subscription_count() == 0:
                raise RuntimeError(f'{topic}: 받는 쪽 없음 (브리지·로봇 확인)')
            time.sleep(0.3)
        jt = JointTrajectory()
        jt.joint_names = list(joint_names)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in positions]
        d = float(duration_s)
        p.time_from_start = Duration(sec=int(d), nanosec=int((d % 1) * 1e9))
        jt.points = [p]
        pub.publish(jt)
