"""相机位姿 NED→ENU 纯函数单测。"""

import math

import pytest

from sensor_bridge.airsim_camera import camera_pose_to_enu


def test_camera_pose_to_enu():
    (east, north, up), yaw = camera_pose_to_enu((10.0, 2.0, -3.0), 0.0)
    assert east == pytest.approx(2.0)
    assert north == pytest.approx(10.0)
    assert up == pytest.approx(3.0)
    assert yaw == pytest.approx(math.pi / 2.0)
