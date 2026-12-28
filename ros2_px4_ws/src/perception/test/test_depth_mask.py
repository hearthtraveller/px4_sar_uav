"""颜色掩码深度的单测（不需要 ROS）。"""

import numpy as np
import pytest

from perception.depth_mask import color_mask_depth

LOW = [15.0, 0.5, 0.4]
HIGH = [40.0, 1.0, 1.0]


def _image_with_orange(size=(100, 120)):
    height, width = size
    image = np.full((height, width, 3), 150, dtype=np.uint8)   # 灰
    image[40:60, 50:70] = (0, 128, 255)                       # BGR 橙
    return image


def test_color_mask_depth_prefers_target_pixels():
    image = _image_with_orange()
    depth = np.full((100, 120), 20.0, dtype=np.float32)
    depth[40:60, 50:70] = 10.0
    result = color_mask_depth(image, depth, (40, 30, 80, 70), (120, 100),
                              lower=LOW, upper=HIGH)
    assert result is not None
    depth_m, u, v = result
    assert depth_m == pytest.approx(10.0)
    assert u == pytest.approx(59.5, abs=2.0)
    assert v == pytest.approx(49.5, abs=2.0)


def test_color_mask_depth_maps_different_resolution():
    image = _image_with_orange()
    depth = np.full((50, 60), 20.0, dtype=np.float32)
    depth[20:30, 25:35] = 7.0
    result = color_mask_depth(image, depth, (40, 30, 80, 70), (60, 50),
                              lower=LOW, upper=HIGH)
    assert result is not None
    assert result[0] == pytest.approx(7.0)


def test_color_mask_depth_no_color_returns_none():
    image = np.full((100, 120, 3), 150, dtype=np.uint8)
    depth = np.full((100, 120), 10.0, dtype=np.float32)
    assert color_mask_depth(image, depth, (0, 0, 120, 100),
                            (120, 100), lower=LOW, upper=HIGH) is None


def test_color_mask_depth_invalid_depth_returns_none():
    image = _image_with_orange()
    depth = np.full((100, 120), np.nan, dtype=np.float32)
    assert color_mask_depth(image, depth, (40, 30, 80, 70),
                            (120, 100), lower=LOW, upper=HIGH) is None


@pytest.mark.parametrize('row', [8, 56])
def test_mask_shared_hfov_ignores_background(row):
    image = np.zeros((72, 128, 3), np.uint8)
    image[row:row + 8, 60:68] = (0, 128, 255)
    depth = np.full((48, 64), 90.0)
    y = row // 2 + 6
    depth[y:y + 4, 30:34] = 7.0
    result = color_mask_depth(image, depth, (0, 0, 128, 72), (64, 48),
                              lower=LOW, upper=HIGH)
    assert result == pytest.approx((7.0, 64, row + 4))


def test_mask_outside_depth_fov_does_not_use_border():
    image = np.zeros((48, 64, 3), np.uint8)
    image[:6, 10:40] = (0, 128, 255)
    depth = np.ones((72, 128))
    assert color_mask_depth(image, depth, (0, 0, 64, 48), (128, 72),
                            lower=LOW, upper=HIGH) is None
