"""像素 + 深度 → 世界坐标（纯函数，便于单测）。

链路与 ``sensor_bridge`` 的点云保持一致：

    像素(u,v) + 深度 d  --针孔-->  光学系 (x 右, y 下, z 前)
    光学系 --固定变换-->            机体 FLU (前, 左, 上)
    机体 FLU + 航向 --旋转-->        ENU 偏移
    ENU 偏移 + 飞机位置 -->         世界 ENU 点

约定：``heading_enu`` 为 ENU 偏航（自东轴逆时针），位置也是 ENU。
"""

import math
from dataclasses import dataclass

import numpy as np

from px4_interface.frames import body_flu_to_enu


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_k(cls, k, width=None, height=None):
        """从 ``sensor_msgs/CameraInfo.k`` 构造（k = [fx,0,cx, 0,fy,cy, 0,0,1]）。"""
        values = list(k)
        if len(values) < 9:
            raise ValueError('CameraInfo.k 长度不足 9')
        fx, cx, fy, cy = float(values[0]), float(values[2]), float(values[4]), float(values[5])
        if width is not None and height is not None:
            if not (0 < cx <= width and 0 < cy <= height):
                # 有些驱动把主点写成 0；此时退回图像中心
                cx, cy = width / 2.0, height / 2.0
        return cls(fx=fx, fy=fy, cx=cx, cy=cy)

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov_deg: float):
        """与 ``airsim_camera`` 的构造方式一致：由水平视场推焦距，主点取中心。"""
        focal = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
        return cls(fx=focal, fy=focal, cx=width / 2.0, cy=height / 2.0)


def pixel_to_optical(u: float, v: float, depth_m: float,
                     intrinsics: CameraIntrinsics) -> np.ndarray:
    """像素 + 深度 → 光学系 (x 右, y 下, z 前)。"""
    z = float(depth_m)
    x = (float(u) - intrinsics.cx) / intrinsics.fx * z
    y = (float(v) - intrinsics.cy) / intrinsics.fy * z
    return np.array([x, y, z], dtype=float)


def optical_to_flu(point: np.ndarray) -> np.ndarray:
    """光学系 (右, 下, 前) → 机体 FLU (前, 左, 上)。"""
    x_right, y_down, z_forward = float(point[0]), float(point[1]), float(point[2])
    return np.array([z_forward, -x_right, -y_down], dtype=float)


def pixel_to_body_flu(u: float, v: float, depth_m: float,
                      intrinsics: CameraIntrinsics) -> np.ndarray:
    return optical_to_flu(pixel_to_optical(u, v, depth_m, intrinsics))


def pixel_to_world_enu(u: float, v: float, depth_m: float,
                       intrinsics: CameraIntrinsics,
                       heading_enu: float,
                       position_enu,
                       pitch_rad: float = 0.0) -> np.ndarray:
    """像素 + 深度 → 世界 ENU 点；pitch_rad 为相机抬头为正。"""
    forward, left, up = pixel_to_body_flu(u, v, depth_m, intrinsics)
    if abs(float(pitch_rad)) > 1e-9:
        c = math.cos(float(pitch_rad))
        s = math.sin(float(pitch_rad))
        forward, up = c * forward - s * up, s * forward + c * up
    east, north, up_world = body_flu_to_enu(forward, left, up, heading_enu)
    return np.array([position_enu[0] + east,
                     position_enu[1] + north,
                     position_enu[2] + up_world], dtype=float)


def depth_patch_median(depth: np.ndarray, u: float, v: float, radius: int = 2):
    """取 ``(u,v)`` 周围方形窗口内有效深度的中位数；无效返回 None。

    中位数比单点更稳（边缘/空洞/反光）。
    """
    if depth is None:
        return None
    height, width = depth.shape[:2]
    x = int(round(u))
    y = int(round(v))
    if not (0 <= x < width and 0 <= y < height):
        return None
    r = max(int(radius), 0)
    patch = depth[max(0, y - r):min(height, y + r + 1),
                  max(0, x - r):min(width, x + r + 1)].astype(float)
    valid = patch[np.isfinite(patch) & (patch > 0.0)]
    if valid.size == 0:
        return None
    return float(np.median(valid))


def depth_bbox_mode(depth: np.ndarray, bbox, *, stride: int = 2,
                    bin_width_m: float = 0.5, center_weight: bool = True,
                    min_points: int = 8):
    """bbox 内深度的**主峰中位数**（比单点/中心 patch 更稳）。

    DINO bbox 里可能同时包含目标和近处/背景；取中心 5×5 很容易打到背景。
    这里在 bbox 内按深度做加权直方图：
    - ``center_weight=True`` 时越靠近 bbox 中心的像素权重越高；
    - 选权重最高的深度 bin，再取该 bin ±``bin_width_m`` 内有效深度的中位数。

    ``bbox`` 使用深度图坐标系 ``(x1, y1, x2, y2)``。无有效深度返回 None。
    """
    if depth is None:
        return None
    height, width = depth.shape[:2]
    if height <= 0 or width <= 0:
        return None
    try:
        x1, y1, x2, y2 = [int(round(float(v))) for v in bbox]
    except (TypeError, ValueError):
        return None
    x1, x2 = max(0, min(x1, x2)), min(width, max(x1, x2))
    y1, y2 = max(0, min(y1, y2)), min(height, max(y1, y2))
    if x2 - x1 < 2 or y2 - y1 < 2:
        return None
    step = max(int(stride), 1)
    patch = depth[y1:y2:step, x1:x2:step].astype(float)
    valid_mask = np.isfinite(patch) & (patch > 0.0)
    valid = patch[valid_mask]
    if valid.size < max(int(min_points), 1):
        return None
    low, high = float(np.min(valid)), float(np.max(valid))
    if high - low < 1e-6:
        return float(np.median(valid))
    bins = max(1, int(math.ceil((high - low) / max(float(bin_width_m), 1e-3))))
    weights = None
    if center_weight:
        patch_h, patch_w = patch.shape[:2]
        cy = (patch_h - 1) / 2.0
        cx = (patch_w - 1) / 2.0
        # 目标通常在 bbox 中心附近；背景（墙/地面）铺满 bbox。
        # sigma 取 bbox 短边的 1/8，避免大面积背景在直方图里压过中心目标。
        sigma = max(patch_w, patch_h) / 8.0
        if sigma > 1e-6:
            ys, xs = np.nonzero(valid_mask)
            dist2 = (xs - cx) ** 2 + (ys - cy) ** 2
            weights = np.exp(-0.5 * dist2 / (sigma * sigma))
    hist, edges = np.histogram(valid, bins=bins, weights=weights)
    peak = int(np.argmax(hist))
    lo, hi = float(edges[peak]), float(edges[peak + 1])
    selected = valid[(valid >= lo) & (valid <= hi)]
    if selected.size == 0:
        return None
    return float(np.median(selected))


def scale_pixel(u: float, v: float, source_size, target_size):
    """AirSim 同相机、相同水平 FOV、方形像素的投影，坐标以图像边界为原点。

    两个焦距的比例由宽度决定。宽高比不同意味着垂直视野不同。
    保留视野外坐标，由采样端剔除。支持标量与 numpy 数组。
    """
    sw, sh = float(source_size[0]), float(source_size[1])
    tw, th = float(target_size[0]), float(target_size[1])
    if min(sw, sh, tw, th) <= 0:
        raise ValueError('图像宽高必须为正')
    scale = tw / sw
    return u * scale, (v - sh / 2.0) * scale + th / 2.0
