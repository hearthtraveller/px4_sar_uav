"""A* 候选速度 → offboard 桥（默认关闭，feature flag）。

安全门：enabled + allow_flight + mission_enable + heartbeat + armed + offboard
+ not failsafe + candidate fresh + speed≤max + active duration≤max_active_s。
碰撞会闭锁。任何条件不满足都不发布。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_interface.state import Px4StateMonitor
from rclpy.node import Node
from std_msgs.msg import Bool, String


def bridge_allowed(*, enabled: bool, allow_flight: bool, armed: bool, offboard: bool,
                   failsafe: bool, age_s: float, timeout_s: float,
                   speed_mps: float, max_speed_mps: float,
                   active_s: float, max_active_s: float,
                   mission_enable: bool = True, collision: bool = False,
                   require_heartbeat: bool = False,
                   heartbeat_age_s: float = None,
                   heartbeat_timeout_s: float = 2.0):
    if not enabled:
        return False, 'disabled'
    if not allow_flight:
        return False, 'flight_not_authorized'
    if not mission_enable:
        return False, 'mission_disabled'
    if collision:
        return False, 'collision'
    if require_heartbeat and (heartbeat_age_s is None
                              or heartbeat_age_s > heartbeat_timeout_s):
        return False, 'heartbeat_stale'
    if not armed or not offboard:
        return False, 'not_armed_offboard'
    if failsafe:
        return False, 'failsafe'
    if age_s > timeout_s:
        return False, 'candidate_stale'
    if speed_mps > max_speed_mps + 1e-6:
        return False, 'speed_limit'
    if active_s > max_active_s:
        return False, 'max_duration'
    return True, 'ok'


class AstarVelocityBridge(Node):
    def __init__(self):
        super().__init__('astar_velocity_bridge')
        self.declare_parameter('candidate_topic', '/astar_follower/velocity_candidate')
        self.declare_parameter('output_topic', '/offboard_bridge/velocity_setpoint')
        self.declare_parameter('enabled', False)
        self.declare_parameter('allow_flight', False)
        self.declare_parameter('max_speed_mps', 0.3)
        self.declare_parameter('candidate_timeout_s', 0.5)
        self.declare_parameter('max_active_s', 10.0)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('mission_enable_topic', '/mission/astar_enable')
        self.declare_parameter('collision_topic', '/sensor/collision')
        self.declare_parameter('heartbeat_topic', '/flight_heartbeat')
        self.declare_parameter('heartbeat_timeout_s', 2.0)
        self.declare_parameter('require_heartbeat', True)
        self._enabled = bool(self.get_parameter('enabled').value)
        self._allow_flight = bool(self.get_parameter('allow_flight').value)
        self._max_speed = float(self.get_parameter('max_speed_mps').value)
        self._timeout = float(self.get_parameter('candidate_timeout_s').value)
        self._max_active = float(self.get_parameter('max_active_s').value)
        self._mission_enable = False
        self._collision_latched = False
        self._require_heartbeat = bool(
            self.get_parameter('require_heartbeat').value)
        self._heartbeat_timeout = float(
            self.get_parameter('heartbeat_timeout_s').value)
        self._heartbeat_at = None
        self._candidate = None
        self._candidate_at = 0.0
        self._active_since = None
        self._monitor = Px4StateMonitor(self)
        self.create_subscription(
            Twist, str(self.get_parameter('candidate_topic').value),
            self._on_candidate, 5)
        self.create_subscription(
            Bool, str(self.get_parameter('mission_enable_topic').value),
            self._on_mission_enable, 10)
        self.create_subscription(
            Bool, str(self.get_parameter('collision_topic').value),
            self._on_collision, 10)
        self.create_subscription(
            String, str(self.get_parameter('heartbeat_topic').value),
            self._on_heartbeat, 10)
        self._pub = self.create_publisher(
            Twist, str(self.get_parameter('output_topic').value), 5)
        self._status_pub = self.create_publisher(String, '~/status', 5)
        rate = max(float(self.get_parameter('rate_hz').value), 2.0)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'astar_velocity_bridge enabled={self._enabled}')

    def _on_candidate(self, msg):
        self._candidate = msg
        self._candidate_at = time.monotonic()

    def _on_mission_enable(self, msg):
        enabled = bool(msg.data)
        if enabled and not self._mission_enable:
            # 下一次任务开始（上升沿）才清除上一次碰撞闭锁；
            # 不能在 disable 时清，否则 abort 后的落地期碰撞消息会漏进下一轮。
            self._collision_latched = False
            self._active_since = None
        self._mission_enable = enabled

    def _on_collision(self, msg):
        if msg.data:
            self._collision_latched = True
            self._active_since = None
            self.get_logger().error('收到显著碰撞：A* 速度桥闭锁')

    def _on_heartbeat(self, _msg):
        self._heartbeat_at = time.monotonic()

    def _tick(self):
        state = self._monitor.snapshot()
        if not self._enabled:
            self._status_pub.publish(String(data='disabled'))
            return
        if not self._mission_enable:
            self._status_pub.publish(String(data='mission_disabled'))
            return
        if self._collision_latched:
            self._status_pub.publish(String(data='collision_abort'))
            return
        if self._candidate is None:
            self._status_pub.publish(String(data='no_candidate'))
            return
        now = time.monotonic()
        speed = math.hypot(self._candidate.linear.x, self._candidate.linear.y)
        active = 0.0 if self._active_since is None else now - self._active_since
        heartbeat_age = (None if self._heartbeat_at is None
                         else now - self._heartbeat_at)
        allowed, reason = bridge_allowed(
            enabled=self._enabled, allow_flight=self._allow_flight,
            mission_enable=self._mission_enable,
            collision=self._collision_latched,
            require_heartbeat=self._require_heartbeat,
            heartbeat_age_s=heartbeat_age,
            heartbeat_timeout_s=self._heartbeat_timeout,
            armed=bool(state.armed),
            offboard=bool(state.offboard), failsafe=bool(state.failsafe),
            age_s=now - self._candidate_at, timeout_s=self._timeout,
            speed_mps=speed, max_speed_mps=self._max_speed,
            active_s=active, max_active_s=self._max_active)
        if allowed:
            if speed > 1e-6 and self._active_since is None:
                self._active_since = now
            self._pub.publish(self._candidate)
        elif reason != 'max_duration':
            # max_duration 是终态，不能重置后重新计时；其余拒绝条件允许恢复。
            self._active_since = None
        self._status_pub.publish(String(
            data=f'allowed={allowed} reason={reason} speed={speed:.2f} '
                 f'mission={self._mission_enable} '
                 f'collision={self._collision_latched} '
                 f'heartbeat_age_s=' + ('n/a' if heartbeat_age is None
                                         else f'{heartbeat_age:.2f}')))


def main(args=None):
    rclpy.init(args=args)
    node = AstarVelocityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
