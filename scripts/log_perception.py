#!/usr/bin/env python3
import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped


def _json_or_raw(msg):
    try:
        return json.loads(msg.data)
    except json.JSONDecodeError:
        return {'raw': msg.data}


class PerceptionLogger(Node):
    def __init__(self):
        super().__init__('perception_flight_logger')
        self.create_subscription(String, '/perception/health', self._on_health, 10)
        self.create_subscription(PoseStamped, '/perception/best', self._on_best, 10)
        self.create_subscription(String, '/perception/best_meta', self._on_best_meta, 10)
        self.create_subscription(String, '/perception/tracks', self._on_tracks, 10)
        self.create_subscription(String, '/perception/people', self._on_people, 10)
        self.create_subscription(String, '/perception/detections', self._on_detections, 10)

    def _on_detections(self, msg):
        print(json.dumps({'wall': round(time.time(), 3), 'topic': 'detections',
                          'data': _json_or_raw(msg)}, ensure_ascii=False), flush=True)

    def _on_people(self, msg):
        print(json.dumps({'wall': round(time.time(), 3), 'topic': 'people',
                          'data': _json_or_raw(msg)}, ensure_ascii=False), flush=True)

    def _on_health(self, msg):
        data = _json_or_raw(msg)
        print(json.dumps({'wall': round(time.time(), 3), 'topic': 'health',
                          'data': data}, ensure_ascii=False), flush=True)

    def _on_best(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        print(json.dumps({'wall': round(time.time(), 3), 'topic': 'best',
                          'stamp': round(stamp, 3),
                          'x': round(msg.pose.position.x, 3),
                          'y': round(msg.pose.position.y, 3),
                          'z': round(msg.pose.position.z, 3)}), flush=True)

    def _on_best_meta(self, msg):
        data = _json_or_raw(msg)
        print(json.dumps({'wall': round(time.time(), 3), 'topic': 'best_meta',
                          'data': data}, ensure_ascii=False), flush=True)

    def _on_tracks(self, msg):
        data = _json_or_raw(msg)
        print(json.dumps({'wall': round(time.time(), 3), 'topic': 'tracks',
                          'data': data}, ensure_ascii=False), flush=True)


def main():
    rclpy.init()
    node = PerceptionLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
