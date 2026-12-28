#!/usr/bin/env python3
"""通过独立 ROS 话题回放四组 UE4 静态 RGB-D。仅检查消息链、跟踪和区域计数。"""

import argparse
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String

from mission.findings import FindingsBook
from mission.people import PeopleSurvey, STATIC_MANNEQUIN_AGE_S
from perception.victim_detector import VictimDetector


def image_msg(array, encoding):
    height, width = array.shape[:2]
    return Image(height=height, width=width, encoding=encoding,
                 step=array.strides[0], data=array.tobytes())


def preview_pose():
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.z = 2.5
    yaw, pitch = math.pi / 2, math.radians(10)
    q = pose.pose.orientation
    q.x = -math.sin(yaw / 2) * math.sin(pitch / 2)
    q.y = math.cos(yaw / 2) * math.sin(pitch / 2)
    q.z = math.sin(yaw / 2) * math.cos(pitch / 2)
    q.w = math.cos(yaw / 2) * math.cos(pitch / 2)
    return pose


def replay(root, driver, executor, multi=False):
    pubs = [driver.create_publisher(kind, '/sar_replay/' + name, 10)
            for kind, name in [(PoseStamped, 'pose'), (Image, 'depth'), (Image, 'image')]]
    frames = []
    detections = {}
    if multi:
        def receive(msg):
            data = json.loads(msg.data)
            detections[data['seq']] = data['detections']
        driver.create_subscription(String, '/sar_replay/detections', receive, 10)
    driver.create_subscription(String, '/sar_replay/people',
                                     lambda msg: frames.append(json.loads(msg.data)), 10)

    def wait_for(condition):
        deadline = time.monotonic() + 35
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError('未收到配对的 ROS 消息')
            executor.spin_once(timeout_sec=0.2)

    wait_for(lambda: driver.count_publishers('/sar_replay/people') and all(p.get_subscription_count() for p in pubs))
    passed = True
    cases = ([('Decoys', (0, 0)), ('NearPair', (2, 0)), ('SplitPair', (1, 1)),
              ('Group', (3, 0))] if multi else
             [('Empty', (0, 0)), ('Inside', (1, 0)), ('Outside', (0, 1)), ('Mixed', (1, 1))])
    for scene, expected in cases:
        path = root / ('SAR_' + scene)
        rgb = cv2.imread(str(path.with_suffix('.png')))
        depth = cv2.imread(str(path.with_suffix('.hdr')), cv2.IMREAD_UNCHANGED)
        if rgb is None or depth is None:
            raise ValueError(f'缺少 RGB-D 配对文件 {path}')
        depth = np.ascontiguousarray(depth[:, :, 2] * 0.01, dtype=np.float32)
        messages = [preview_pose(), image_msg(depth, '32FC1'), image_msg(rgb, 'bgr8')]
        # 合成时间轴。场景间隔大于跟踪 TTL。加宽的区域用于检验同帧两份记录。
        if multi and frames:
            time.sleep(4.2)  # expire prior scene associations
        start = driver.get_clock().now().nanoseconds / 1e9 if multi else 100 + len(frames) * 2
        normal, wide = [PeopleSurvey([(-3, 5), (east, 5), (east, 11), (-3, 11)],
                                     'mannequin', start - 0.1, FindingsBook(merge_revisits=True),
                                     static_mannequin=multi)
                        for east in (3, 7)]
        outside = set()
        ids = None
        for i in range(5):
            if multi and i:
                time.sleep(max(0., .4 - (time.monotonic() - sent)))
            sent = time.monotonic()
            stamp = (driver.get_clock().now().to_msg() if multi else
                     Time(seconds=start, nanoseconds=i * 400000000).to_msg())
            count = len(frames)
            for pub, msg in zip(pubs, messages):
                msg.header.stamp = stamp
                pub.publish(msg)
            wait_for(lambda: len(frames) > count)
            frame = frames[-1]
            now = driver.get_clock().now().nanoseconds / 1e9 if multi else start + i * 0.4 + 0.05
            limit = STATIC_MANNEQUIN_AGE_S if multi else 2.
            for item, _, finding in normal.consume(frame, now, limit, now - start):
                if finding is None:
                    outside.add(item['track_id'])
            wide.consume(frame, now, limit, now - start)
            current = sorted(p['track_id'] for p in frame['people'])
            if i == 2:
                ids = current
            ok = (frame['inference_ok'] and normal.frames == i + 1
                  and len(wide.book) == (sum(expected) if i >= 2 else 0)
                  and current == (ids if i >= 2 else []) and len(current) == len(wide.book)
                  and (len(normal.book), len(outside)) == (expected if i >= 2 else (0, 0)))
            passed &= ok
            info = {}
            if multi:
                wait_for(lambda: frame['seq'] in detections)
                info = dict(age_s=round(now - frame['stamp'], 3),
                            detections=detections.pop(frame['seq']),
                            positions=[f.world_enu for f in normal.book.confirmed()])
            print(json.dumps(dict(scene=scene, index=i + 1, frame=frame, passed=ok, **info,
                                  inside=len(normal.book), outside_tracks=len(outside),
                                  wide_inside=len(wide.book))), flush=True)
    return 0 if passed else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--multi', action='store_true', help='Use group fixtures and real message age')
    parser.add_argument('--compact', action='store_true', help='Use the short Qwen person prompt')
    parser.add_argument('--static-association', action='store_true',
                        help='Use ground-plane associations for static mannequin fixtures')
    args = parser.parse_args()
    if args.static_association and not args.multi:
        parser.error('--static-association requires --multi')
    rclpy.init(args=['--ros-args', '-p', 'detector:=dino', '-p', 'target_prompt:=mannequin',
                      '-p', 'verify_backend:=qwen', '-p', 'qwen_verify_timeout_s:=3.0' if args.multi else 'qwen_verify_timeout_s:=10.0',
                      '-p', 'compact_people_verify:=' + str(args.compact).lower(),
                      '-p', 'static_mannequin:=' + str(args.static_association).lower(),
                      '-p', 'allow_bottom_people:=' + str(args.multi).lower(),
                      '-p', 'track_gate_m:=2.5' if args.multi else 'track_gate_m:=2.0',
                      '-p', 'dino_timeout_s:=10.0', '-p', 'max_rate_hz:=100.0',
                      '-r', '/airsim_camera/pose:=/sar_replay/pose',
                      '-r', '/airsim_camera/image:=/sar_replay/image',
                      '-r', '/airsim_camera/depth:=/sar_replay/depth',
                      '-r', '/perception/people:=/sar_replay/people',
                      '-p', 'detections_topic:=/sar_replay/detections',
                      '-r', '/perception/health:=/sar_replay/health',
                      '-r', '/perception/best_meta:=/sar_replay/best_meta',
                      '-r', '__ns:=/sar_replay'])
    detector = VictimDetector()
    driver = Node('preview_driver', use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(detector)
    executor.add_node(driver)
    try:
        return replay(args.root, driver, executor, args.multi)
    finally:
        executor.shutdown()
        detector.destroy_node()
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
