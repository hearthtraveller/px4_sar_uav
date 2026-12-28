#!/usr/bin/env python3
"""Save front-camera samples by ROS acquisition stamp for manual visibility review."""

import argparse
from pathlib import Path

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image

from perception.victim_detector import _decode_rgb


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    args.folder.mkdir(parents=True, exist_ok=False)

    def record(msg):
        stamp = msg.header.stamp
        path = args.folder / f'{stamp.sec}.{stamp.nanosec:09d}.jpg'
        if not cv2.imwrite(str(path), _decode_rgb(msg), [cv2.IMWRITE_JPEG_QUALITY, 94]):
            raise OSError(f'Failed to save {path}')

    rclpy.init()
    node = rclpy.create_node('sar_frame_recorder')
    node.create_subscription(Image, '/airsim_camera/image', record, 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
