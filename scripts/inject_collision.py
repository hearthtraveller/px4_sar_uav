#!/usr/bin/env python3
"""测试专用：延迟注入一次显著碰撞脉冲。

只在 SITL 故障注入时使用；不会改动 AirSim 场景，也不控制飞控。
启动后先以 ``rate_hz`` 发 false，等 ``delay_s`` 秒后发 ``duration_s`` 秒 true，
再恢复 false 并退出。提前启动可让 DDS 完成匹配，避免“注入消息晚到”。
"""

import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


class CollisionInjector(Node):
    def __init__(self, topic: str, delay_s: float, duration_s: float,
                 rate_hz: float):
        super().__init__('collision_injector')
        self._pub = self.create_publisher(Bool, topic, 10)
        self._delay = max(float(delay_s), 0.0)
        self._duration = max(float(duration_s), 0.1)
        self._period = 1.0 / max(float(rate_hz), 1.0)
        self._started = time.monotonic()
        self._done = False
        self.create_timer(self._period, self._tick)
        self.get_logger().info(
            f'碰撞注入器就绪：topic={topic} delay={self._delay:.1f}s '
            f'duration={self._duration:.1f}s rate={rate_hz:.1f}Hz')

    def _tick(self):
        elapsed = time.monotonic() - self._started
        active = self._delay <= elapsed < self._delay + self._duration
        self._pub.publish(Bool(data=active))
        if elapsed >= self._delay + self._duration + 0.5 and not self._done:
            self._done = True
            self._pub.publish(Bool(data=False))
            self.get_logger().info('碰撞注入结束')
            raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/sensor/collision')
    parser.add_argument('--delay-s', type=float, default=12.0)
    parser.add_argument('--duration-s', type=float, default=4.0)
    parser.add_argument('--rate-hz', type=float, default=10.0)
    args = parser.parse_args()
    rclpy.init()
    node = CollisionInjector(args.topic, args.delay_s, args.duration_s,
                             args.rate_hz)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
