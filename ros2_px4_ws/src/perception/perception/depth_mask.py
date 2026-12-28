"""bbox 内颜色掩码 → 目标深度/质心（纯 numpy，不依赖 ROS/OpenCV）。

动机（2026-12-05 实测）：DINO 大框中心会打到背景，orange 真实 43 m 被估成 27 m。
orange/cone 这类目标有明显颜色；在 bbox 内做 HSV 掩码，只用目标像素的深度，
比 bbox 中心/整框深度主峰更稳。找不到足够颜色像素时由调用方回退。
"""

import numpy as np

from .detectors import bgr_to_hsv
from .geometry import scale_pixel


def color_mask_depth(bgr: np.ndarray, depth: np.ndarray, bbox, depth_size,
                     *, lower, upper, min_pixels: int = 8):
    """返回 ``(depth_m, u, v)``：bbox 内颜色掩码像素的深度中位数与质心。

    坐标使用彩色图像坐标系，深度图按同相机水平视场投影。
    无足够有效像素返回 None。
    """
    if bgr is None or depth is None or depth_size is None:
        return None
    height, width = bgr.shape[:2]
    try:
        x1, y1, x2, y2 = [int(round(float(v))) for v in bbox]
    except (TypeError, ValueError):
        return None
    x1, x2 = max(0, min(x1, x2)), min(width, max(x1, x2))
    y1, y2 = max(0, min(y1, y2)), min(height, max(y1, y2))
    if x2 - x1 < 2 or y2 - y1 < 2:
        return None
    crop = bgr[y1:y2, x1:x2]
    hsv = bgr_to_hsv(crop)
    low = np.asarray(lower, dtype=np.float32)
    high = np.asarray(upper, dtype=np.float32)
    if low[0] > high[0]:
        hue_ok = (hsv[..., 0] >= low[0]) | (hsv[..., 0] <= high[0])
    else:
        hue_ok = (hsv[..., 0] >= low[0]) & (hsv[..., 0] <= high[0])
    mask = (hue_ok
            & (hsv[..., 1] >= low[1]) & (hsv[..., 1] <= high[1])
            & (hsv[..., 2] >= low[2]) & (hsv[..., 2] <= high[2]))
    ys, xs = np.nonzero(mask)
    if xs.size < max(int(min_pixels), 1):
        return None
    depth_h, depth_w = depth.shape[:2]
    if tuple(depth_size) != (depth_w, depth_h) or not depth_w or not depth_h:
        return None
    dx, dy = scale_pixel(x1 + xs + 0.5, y1 + ys + 0.5, (width, height), depth_size)
    in_view = (dx >= 0) & (dx < depth_w) & (dy >= 0) & (dy < depth_h)
    values = depth[dy[in_view].astype(int), dx[in_view].astype(int)].astype(float)
    valid = np.isfinite(values) & (values > 0.0)
    if valid.sum() < max(int(min_pixels), 1):
        return None
    u = float(x1 + xs[in_view][valid].mean() + 0.5)
    v = float(y1 + ys[in_view][valid].mean() + 0.5)
    return float(np.median(values[valid])), u, v
