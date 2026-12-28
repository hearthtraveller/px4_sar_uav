"""人员/目标检测节点：RGB(+深度) → 检测框 + 世界系位置（ENU）。

输入：
  ``image_topic``         sensor_msgs/Image（bgr8/rgb8）
  ``depth_topic``         sensor_msgs/Image（32FC1 米 / 16UC1 毫米，可缺省）
  ``camera_info_topic``   sensor_msgs/CameraInfo
  PX4 状态（位置/航向，来自 px4_interface 的 Px4StateMonitor）

输出：
  ``~/detections``（std_msgs/String，JSON）：每帧的检测列表（bbox / 分数 / 深度 / 世界点）
  ``~/tracks``（std_msgs/String，JSON）：多帧关联后的轨道（hits / confirmed / 世界点）
  ``~/best``（geometry_msgs/PoseStamped，map）：**已确认**目标里分数最高的，供任务层悬停/记录

安全边界：本节点**只发布观测**，不发任何飞控指令；世界点只在 PX4 位置新鲜时给出。
"""

import json
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from px4_interface.frames import ned_to_enu, ned_yaw_to_enu_yaw
from px4_interface.state import Px4StateMonitor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from .depth_mask import color_mask_depth
from .detectors import (bbox_area_ratio, bottom_person_candidate,
                        filter_detection_gates, make_detector)
from .geometry import (CameraIntrinsics, depth_bbox_mode, depth_patch_median,
                       pixel_to_body_flu, pixel_to_world_enu, scale_pixel)
from .qwen_verify import crop_bgr_to_jpeg, crop_bounds, verify_crop
from .tracking import TargetTracker, label_matches, verified_people, world_up_ok


def _msg_stamp(msg) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def _decode_rgb(msg: Image):
    """sensor_msgs/Image → HxWx3 BGR uint8。"""
    channels = 3
    array = np.frombuffer(msg.data, dtype=np.uint8)
    expected = int(msg.height) * int(msg.width) * channels
    if array.size < expected:
        raise ValueError(f'图像数据不足：{array.size} < {expected}')
    image = array[:expected].reshape(int(msg.height), int(msg.width), channels)
    if msg.encoding == 'rgb8':
        image = image[..., ::-1]
    elif msg.encoding != 'bgr8':
        raise ValueError(f'不支持的图像编码：{msg.encoding}')
    return np.ascontiguousarray(image)


def _decode_depth(msg: Image):
    """sensor_msgs/Image → HxW float32（米）。"""
    if msg.encoding == '32FC1':
        array = np.frombuffer(msg.data, dtype=np.float32)
        expected = int(msg.height) * int(msg.width)
        if array.size < expected:
            raise ValueError(f'深度数据不足：{array.size} < {expected}')
        return array[:expected].reshape(int(msg.height), int(msg.width))
    if msg.encoding == '16UC1':
        array = np.frombuffer(msg.data, dtype=np.uint16)
        expected = int(msg.height) * int(msg.width)
        if array.size < expected:
            raise ValueError(f'深度数据不足：{array.size} < {expected}')
        return array[:expected].reshape(int(msg.height), int(msg.width)).astype(np.float32) / 1000.0
    raise ValueError(f'不支持的深度编码：{msg.encoding}')


class VictimDetector(Node):
    def __init__(self) -> None:
        super().__init__('victim_detector')
        self.declare_parameter('image_topic', '/airsim_camera/image')
        self.declare_parameter('depth_topic', '/airsim_camera/depth')
        self.declare_parameter('camera_info_topic', '/airsim_camera/camera_info')
        self.declare_parameter('detector', 'color')
        self.declare_parameter('hsv_lower', [15.0, 0.5, 0.4])
        self.declare_parameter('hsv_upper', [40.0, 1.0, 1.0])
        self.declare_parameter('min_area_px', 200.0)
        self.declare_parameter('max_area_px', 1.0e9)
        self.declare_parameter('min_score', 0.4)
        self.declare_parameter('label', 'target')
        self.declare_parameter('max_rate_hz', 5.0)
        self.declare_parameter('depth_patch_px', 2)
        self.declare_parameter('min_depth_m', 0.3)
        self.declare_parameter('max_depth_m', 60.0)
        self.declare_parameter('detections_topic', '~/detections')
        self.declare_parameter('best_topic', '~/best')
        self.declare_parameter('best_meta_topic', '/perception/best_meta')
        self.declare_parameter('tracks_topic', '~/tracks')
        self.declare_parameter('track_gate_m', 2.0)
        self.declare_parameter('static_mannequin', False)
        self.declare_parameter('track_confirm_hits', 3)
        self.declare_parameter('track_ttl_s', 4.0)
        self.declare_parameter('h_min_area', 120.0)   # 像素→世界点所需的最小 bbox 面积
        # --- 开放词表 DINO backend ---
        self.declare_parameter('target_prompt', '')
        self.declare_parameter('target_prompts', '')
        self.declare_parameter('best_label', '')
        self.declare_parameter('dino_url', 'http://127.0.0.1:18082/detect')
        self.declare_parameter('dino_box_threshold', 0.4)
        self.declare_parameter('dino_text_threshold', 0.25)
        self.declare_parameter('dino_timeout_s', 2.0)
        # --- 检测框合理性门 ---
        self.declare_parameter('max_bbox_area_ratio', 0.5)
        self.declare_parameter('min_bbox_aspect', 0.15)
        self.declare_parameter('max_bbox_aspect', 2.5)
        self.declare_parameter('reject_clipped_bbox', True)
        self.declare_parameter('allow_bottom_people', False)
        self.declare_parameter('bbox_edge_margin_px', 5.0)
        self.declare_parameter('clip_min_area_ratio', 0.05)
        # --- bbox 内鲁棒深度 ---
        self.declare_parameter('use_bbox_depth_mode', True)
        self.declare_parameter('use_color_depth_mask', True)
        self.declare_parameter('color_mask_min_pixels', 8)
        self.declare_parameter('depth_mode_stride', 2)
        self.declare_parameter('depth_mode_bin_m', 0.5)
        self.declare_parameter('depth_mode_min_points', 8)
        self.declare_parameter('depth_pair_tolerance_s', 0.05)
        self.declare_parameter('max_pending_image_age_s', 5.0)
        self.declare_parameter('max_input_age_s', 0.0)
        # --- Qwen 语义复核（只在新 track 确认时调用一次） ---
        self.declare_parameter('verify_backend', 'none')  # none | qwen
        self.declare_parameter('compact_people_verify', False)
        self.declare_parameter('qwen_url', 'http://127.0.0.1:18081/v1/chat/completions')
        self.declare_parameter('qwen_verify_timeout_s', 3.0)
        self.declare_parameter('qwen_verify_min_confidence', 0.5)
        self.declare_parameter('verify_crop_margin_ratio', 0.5)
        self.declare_parameter('verify_upscale_min_px', 224)
        self.declare_parameter('verify_min_bbox_side_px', 12)
        self.declare_parameter('verify_crop_jpeg_quality', 85)
        # --- 健康/新鲜度 ---
        self.declare_parameter('pose_topic', '/airsim_camera/pose')
        self.declare_parameter('pose_wait_s', 0.5)
        self.declare_parameter('health_topic', '/perception/health')
        self.declare_parameter('health_rate_hz', 2.0)
        self.declare_parameter('max_frame_age_s', 2.0)
        self.declare_parameter('max_world_up_m', 0.0)

        self._min_score = float(self.get_parameter('min_score').value)
        self._max_rate_s = 1.0 / max(float(self.get_parameter('max_rate_hz').value), 0.1)
        self._depth_patch = int(self.get_parameter('depth_patch_px').value)
        self._min_depth = float(self.get_parameter('min_depth_m').value)
        self._max_depth = float(self.get_parameter('max_depth_m').value)
        self._h_min_area = float(self.get_parameter('h_min_area').value)
        self._label = str(self.get_parameter('label').value)
        raw_prompts = str(self.get_parameter('target_prompts').value).strip()
        prompts = [part.strip() for part in raw_prompts.split(',')
                   if part.strip()]
        if not prompts:
            single = str(self.get_parameter('target_prompt').value).strip()
            prompts = [single] if single else []
        self._target_prompts = prompts
        self._best_label = str(self.get_parameter('best_label').value).strip()
        self._detectors = []
        self._confirm_hits = max(int(self.get_parameter('track_confirm_hits').value), 1)
        self._tracker = TargetTracker(
            static_mannequin=bool(self.get_parameter('static_mannequin').value),
            gate_m=float(self.get_parameter('track_gate_m').value),
            confirm_hits=self._confirm_hits,
            ttl_s=float(self.get_parameter('track_ttl_s').value))
        self._max_area_ratio = float(self.get_parameter('max_bbox_area_ratio').value)
        self._min_aspect = float(self.get_parameter('min_bbox_aspect').value)
        self._max_aspect = float(self.get_parameter('max_bbox_aspect').value)
        self._reject_clipped = bool(self.get_parameter('reject_clipped_bbox').value)
        self._edge_margin = float(self.get_parameter('bbox_edge_margin_px').value)
        self._clip_min_area_ratio = float(
            self.get_parameter('clip_min_area_ratio').value)
        self._max_frame_age = float(self.get_parameter('max_frame_age_s').value)
        self._max_world_up = float(
            self.get_parameter('max_world_up_m').value)
        self._use_bbox_depth_mode = bool(
            self.get_parameter('use_bbox_depth_mode').value)
        self._use_color_mask = bool(
            self.get_parameter('use_color_depth_mask').value)
        self._color_mask_min_pixels = max(
            int(self.get_parameter('color_mask_min_pixels').value), 1)
        self._hsv_lower = [float(v) for v in self.get_parameter('hsv_lower').value]
        self._hsv_upper = [float(v) for v in self.get_parameter('hsv_upper').value]
        self._depth_mode_stride = max(
            int(self.get_parameter('depth_mode_stride').value), 1)
        self._depth_mode_bin = float(
            self.get_parameter('depth_mode_bin_m').value)
        self._depth_mode_min_points = max(
            int(self.get_parameter('depth_mode_min_points').value), 1)
        self._verify_backend = str(
            self.get_parameter('verify_backend').value).strip().lower()
        self._allow_bottom_people = bool(self.get_parameter('allow_bottom_people').value)
        self._compact_people = bool(self.get_parameter('compact_people_verify').value)
        if ((self._compact_people or self._tracker.static_mannequin)
                and (self._verify_backend != 'qwen' or self._confirm_hits < 3)):
            raise ValueError('精简人员复核和静态假人关联需要 Qwen 和至少三帧命中')
        if self._allow_bottom_people and not (
                self.get_parameter('detector').value == 'dino'
                and self._verify_backend == 'qwen' and self._confirm_hits >= 3
                and self._reject_clipped and self._use_bbox_depth_mode):
            raise ValueError('下缘人体候选需要 DINO、贴边过滤、深度主峰、至少 3 帧及 Qwen')
        self._qwen_url = str(self.get_parameter('qwen_url').value)
        self._qwen_timeout = float(
            self.get_parameter('qwen_verify_timeout_s').value)
        self._qwen_min_confidence = float(
            self.get_parameter('qwen_verify_min_confidence').value)
        self._verify_margin = float(
            self.get_parameter('verify_crop_margin_ratio').value)
        self._verify_quality = int(
            self.get_parameter('verify_crop_jpeg_quality').value)
        self._verify_upscale = int(
            self.get_parameter('verify_upscale_min_px').value)
        self._verify_min_side = float(
            self.get_parameter('verify_min_bbox_side_px').value)
        self._verified_tracks = {}
        self._verified_world = {}
        self._rejected_tracks = set()
        self._verify_counts = {'ok': 0, 'rejected': 0, 'error': 0, 'skipped': 0}
        self._last_verify = None
        self._detector = self._build_detector()
        self._intrinsics = None
        self._depth_frames = []
        self._pose_frames = []
        self._pending_images = deque(maxlen=8)
        self._pair_tolerance_s = float(
            self.get_parameter('depth_pair_tolerance_s').value)
        self._max_pending_age_s = float(
            self.get_parameter('max_pending_image_age_s').value)
        self._max_input_age_s = float(self.get_parameter('max_input_age_s').value)
        if not math.isfinite(self._max_input_age_s) or self._max_input_age_s < 0:
            raise ValueError('max_input_age_s must be finite and nonnegative')
        self._expired_inputs = 0
        self._pose_wait_s = float(self.get_parameter('pose_wait_s').value)
        self._last_image_at = 0.0
        self._last_image_monotonic = None
        self._last_detection_monotonic = None
        self._last_detection_stamp = None
        self._last_best_monotonic = None
        self._frames = 0
        self._detection_count = 0
        self._last_rejects = []
        self._reject_counts = {}
        self._dino_latency_ms = None
        self._sequence = 0
        self._monitor = Px4StateMonitor(self)

        self._detections_pub = self.create_publisher(
            String, str(self.get_parameter('detections_topic').value), 10)
        self._people_pub = self.create_publisher(String, '/perception/people', 10)
        self._tracks_pub = self.create_publisher(
            String, str(self.get_parameter('tracks_topic').value), 10)
        self._best_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter('best_topic').value), 10)
        self._best_meta_pub = self.create_publisher(
            String, str(self.get_parameter('best_meta_topic').value), 10)
        self._health_pub = self.create_publisher(
            String, str(self.get_parameter('health_topic').value), 10)
        self._frame_size = (0, 0)
        health_hz = max(float(self.get_parameter('health_rate_hz').value), 0.5)
        self.create_timer(1.0 / health_hz, self._publish_health)

        # 相机节点用默认 RELIABLE 发布；检测器必须用 RELIABLE 订阅，
        # 否则大的 depth 消息在 BEST_EFFORT 下会被丢弃，同帧配对失败。
        self.create_subscription(
            Image, str(self.get_parameter('image_topic').value),
            self._on_image, 10)
        self.create_subscription(
            Image, str(self.get_parameter('depth_topic').value),
            self._on_depth, 10)
        self.create_subscription(
            PoseStamped, str(self.get_parameter('pose_topic').value),
            self._on_camera_pose, 10)
        self.create_timer(0.2, self._try_pair)
        self.create_subscription(
            CameraInfo, str(self.get_parameter('camera_info_topic').value),
            self._on_info, 10)
        self.get_logger().info(
            f'检测器就绪：{self._detector.__class__.__name__}；'
            f'输出 {self.get_parameter("detections_topic").value}')

    def _build_detector(self):
        kind = str(self.get_parameter('detector').value).strip().lower()
        label = self._label
        if kind == 'dino':
            # DINO 的 label 直接用 prompt，便于报告里看出目标语义
            label = ''
        kwargs = {
            'lower': [float(v) for v in self.get_parameter('hsv_lower').value],
            'upper': [float(v) for v in self.get_parameter('hsv_upper').value],
            'min_area': float(self.get_parameter('min_area_px').value),
            'max_area': float(self.get_parameter('max_area_px').value),
            'label': label,
            'prompt': str(self.get_parameter('target_prompt').value),
            'url': str(self.get_parameter('dino_url').value),
            'box_threshold': float(self.get_parameter('dino_box_threshold').value),
            'text_threshold': float(self.get_parameter('dino_text_threshold').value),
            'timeout_s': float(self.get_parameter('dino_timeout_s').value),
        }
        try:
            if kind == 'dino':
                if not self._target_prompts:
                    raise ValueError('dino 需要 target_prompt/target_prompts')
                detectors = []
                for prompt in self._target_prompts:
                    item = dict(kwargs)
                    item['prompt'] = prompt
                    detectors.append(make_detector('dino', **item))
                self._detectors = detectors
                return detectors[0]
            if len(self._target_prompts) > 1:
                self.get_logger().warn(
                    f'多 prompt 仅 dino 支持；{kind} 只用第一个 prompt')
            detector = make_detector(kind, **kwargs)
            self._detectors = [detector]
            return detector
        except ImportError as exc:
            raise SystemExit(
                f'检测器 {kind!r} 需要 OpenCV/PIL，但 import 失败：{exc}\n'
                '本机 numpy 2.x 与系统 cv2 不兼容时，请用 PYTHONNOUSERSITE=1 启动。') from exc
        except ValueError as exc:
            raise SystemExit(f'检测器 {kind!r} 配置错误：{exc}') from exc

    # ------------------------------------------------------------------
    # 订阅
    # ------------------------------------------------------------------

    def _on_info(self, msg: CameraInfo) -> None:
        self._intrinsics = CameraIntrinsics.from_k(msg.k, msg.width, msg.height)

    def _on_depth(self, msg: Image) -> None:
        try:
            depth = _decode_depth(msg)
        except ValueError as exc:
            self.get_logger().warn(f'深度解码失败：{exc}', throttle_duration_sec=10.0)
            return
        stamp = _msg_stamp(msg)
        self._depth_frames.append((stamp, depth, (msg.width, msg.height)))
        if len(self._depth_frames) > 20:
            self._depth_frames.pop(0)
        self._try_pair()

    def _on_image(self, msg: Image) -> None:
        try:
            image = _decode_rgb(msg)
        except ValueError as exc:
            self.get_logger().warn(f'图像解码失败：{exc}', throttle_duration_sec=10.0)
            return
        self._pending_images.append(
            (_msg_stamp(msg), msg, image, time.monotonic()))
        self._try_pair()

    def _on_camera_pose(self, msg: PoseStamped) -> None:
        try:
            q = msg.pose.orientation
            # ROS camera FLU axes: positive pitch rotates the optical axis down.
            heading_enu = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z))
            pitch_up = math.asin(max(-1.0, min(1.0, 2 * (q.x * q.z - q.w * q.y))))
            position = (float(msg.pose.position.x),
                        float(msg.pose.position.y),
                        float(msg.pose.position.z))
            stamp = _msg_stamp(msg)
            self._pose_frames.append((stamp, position, heading_enu, pitch_up))
            if len(self._pose_frames) > 20:
                self._pose_frames.pop(0)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(
                f'相机位姿解析失败：{exc}', throttle_duration_sec=5.0)
            return
        self._try_pair()

    @staticmethod
    def _closest_index(frames, stamp: float, tolerance: float):
        best = None
        best_diff = None
        for index, frame in enumerate(frames):
            diff = abs(frame[0] - stamp)
            if diff <= tolerance and (best_diff is None or diff < best_diff):
                best, best_diff = index, diff
        return best

    def _try_pair(self) -> None:
        """把图像、同 stamp 的深度和相机位姿配对后再做检测。

        2026-12-05 实测：分开订阅时，用“处理时刻的最新 PX4 航向”会把
        移动/转航向中的目标投影到错误方位（距离稳定、方位两簇跳变）。
        相机节点发布的 ~/pose 与图像同 stamp；这里优先用它。
        没有 pose 话题时，等待 0.5 s 后回退到 PX4 状态。
        """
        while self._pending_images:
            now = time.monotonic()
            stamp, msg, image, queued_at = self._pending_images[0]
            # A blocking semantic check may leave older samples in DDS. Use the
            # source stamp, not the instant the subscriber finally received it.
            if self._max_input_age_s > 0:
                clock_s = self.get_clock().now().nanoseconds / 1e9
                if not stamp <= clock_s <= stamp + self._max_input_age_s:
                    self._pending_images.popleft()
                    self._expired_inputs += 1
                    for frames in (self._depth_frames, self._pose_frames):
                        index = self._closest_index(frames, stamp, self._pair_tolerance_s)
                        if index is not None:
                            frames.pop(index)
                    continue
            depth_index = self._closest_index(
                self._depth_frames, stamp, self._pair_tolerance_s)
            if depth_index is None:
                if now - queued_at > self._max_pending_age_s:
                    self._pending_images.popleft()
                    self.get_logger().warn(
                        '图像没有匹配的同帧深度，丢弃（避免用旧深度）',
                        throttle_duration_sec=5.0)
                return
            pose_index = self._closest_index(
                self._pose_frames, stamp, self._pair_tolerance_s)
            if pose_index is not None:
                _, position_enu, heading_enu, pitch_up = self._pose_frames.pop(pose_index)
                pose_source = 'camera'
                pose_age = 0.0
            else:
                if now - queued_at < self._pose_wait_s:
                    return
                state = self._monitor.snapshot()
                if (state.position_ned is None
                        or math.isnan(state.heading)):
                    if now - queued_at > self._max_pending_age_s:
                        self._pending_images.popleft()
                        self.get_logger().warn(
                            '图像没有匹配的同帧深度/位姿，丢弃',
                            throttle_duration_sec=5.0)
                    return
                position_enu = np.array(ned_to_enu(*state.position_ned))
                heading_enu = ned_yaw_to_enu_yaw(state.heading)
                pitch_up = 0.0
                pose_source = 'px4_fallback'
                pose_age = self._monitor.position_age_s()
            self._pending_images.popleft()
            _, depth, depth_size = self._depth_frames.pop(depth_index)
            self._process_image(msg, image, depth, depth_size,
                                position_enu, heading_enu,
                                pose_source, pose_age, pitch_up)

    def _process_image(self, msg: Image, image, depth_img, depth_size,
                       position_enu, heading_enu, pose_source,
                       pose_age, pitch_up=0.0) -> None:
        now = time.monotonic()
        if now - self._last_image_at < self._max_rate_s:
            return
        self._last_image_at = now
        if self._intrinsics is None:
            # 没有 CameraInfo 时按 90° 水平视场兜底（与 airsim_camera 默认一致）
            self._intrinsics = CameraIntrinsics.from_hfov(
                int(msg.width), int(msg.height), 90.0)

        self._frames += 1
        self._last_image_monotonic = now
        raw = []
        latencies = []
        inference_ok = True
        for detector in self._detectors:
            try:
                raw.extend(detector.detect(image))
                latency = getattr(detector, 'last_latency_ms', None)
                if latency is not None:
                    latencies.append(float(latency))
            except Exception as exc:  # noqa: BLE001 - 单个 prompt 失败不影响其他
                inference_ok = False
                self.get_logger().warn(
                    f'检测失败（{detector.__class__.__name__}）：'
                    f'{type(exc).__name__}: {exc}',
                    throttle_duration_sec=2.0)
        self._dino_latency_ms = max(latencies) if latencies else None

        # 先做几何合理性门：拒绝贴边 / 整面墙 / 极端长宽比。
        raw, rejected = filter_detection_gates(
            raw, int(msg.width), int(msg.height),
            max_area_ratio=self._max_area_ratio,
            min_aspect=self._min_aspect,
            max_aspect=self._max_aspect,
            reject_clipped=self._reject_clipped,
            edge_margin_px=self._edge_margin,
            clip_min_area_ratio=self._clip_min_area_ratio,
            allow_bottom_people=self._allow_bottom_people)
        self._last_rejects = []
        for det, reason in rejected:
            self._last_rejects.append({
                'bbox': [round(float(v), 1) for v in
                         (det.x1, det.y1, det.x2, det.y2)],
                'score': round(float(det.score), 3),
                'reason': reason,
            })
            self._reject_counts[reason] = self._reject_counts.get(reason, 0) + 1
        if rejected:
            self.get_logger().warn(
                f'几何门拒绝 {len(rejected)} 个：'
                + '；'.join(f'{r} ({d.score:.2f})' for d, r in rejected[:3]),
                throttle_duration_sec=2.0)

        pose_fresh = (pose_source == 'camera'
                      or self._monitor.position_fresh())

        detections = []
        det_objects = []
        worlds = []
        for det in raw:
            if det.score < self._min_score:
                continue
            item = det.to_dict()
            bottom = (self._allow_bottom_people
                      and bbox_area_ratio(det, msg.width, msg.height) < self._clip_min_area_ratio
                      and bottom_person_candidate(det, msg.width, msg.height, self._edge_margin))
            if bottom:
                item['bottom_candidate'] = True
            item['depth_m'] = None
            item['depth_source'] = None
            item['range_m'] = None
            item['world_enu'] = None
            world_point = None
            u, v = det.center
            if (depth_img is not None and depth_size is not None
                    and det.area >= self._h_min_area):
                depth = None
                depth_source = None
                if self._use_color_mask and det.label.lower() not in ('person', 'mannequin'):
                    masked = color_mask_depth(
                        image, depth_img,
                        (det.x1, det.y1, det.x2, det.y2), depth_size,
                        lower=self._hsv_lower, upper=self._hsv_upper,
                        min_pixels=self._color_mask_min_pixels)
                    if masked is not None:
                        depth, u, v = masked
                        depth_source = 'color_mask'
                if depth is None and self._use_bbox_depth_mode:
                    dsu, dsv = scale_pixel(det.x1, det.y1, (msg.width, msg.height),
                                           depth_size)
                    deu, dev = scale_pixel(det.x2, det.y2, (msg.width, msg.height),
                                           depth_size)
                    depth = depth_bbox_mode(
                        depth_img, (dsu, dsv, deu, dev),
                        stride=self._depth_mode_stride,
                        bin_width_m=self._depth_mode_bin,
                        min_points=self._depth_mode_min_points)
                    if depth is not None:
                        depth_source = 'bbox_mode'
                if depth is None:
                    du, dv = scale_pixel(u, v, (msg.width, msg.height),
                                         depth_size)
                    depth = depth_patch_median(depth_img, du, dv,
                                               self._depth_patch)
                    if depth is not None:
                        depth_source = 'center_patch'
                if depth is not None and self._min_depth <= depth <= self._max_depth:
                    item['depth_m'] = round(float(depth), 3)
                    item['depth_source'] = depth_source
                    flu = pixel_to_body_flu(u, v, depth, self._intrinsics)
                    item['range_m'] = round(float(np.linalg.norm(flu)), 3)
                    if position_enu is not None and heading_enu is not None and pose_fresh:
                        world_point = pixel_to_world_enu(
                            u, v, depth, self._intrinsics, heading_enu, position_enu, pitch_rad=pitch_up)
                        item['world_enu'] = [round(float(c), 2) for c in world_point]
            if bottom and (pose_source != 'camera' or item['depth_source'] != 'bbox_mode'
                           or world_point is None or not np.isfinite(world_point).all()):
                reason = 'bottom_missing_rgbd_pose'
                self._last_rejects.append(dict(bbox=item['bbox'], score=item['score'],
                                               reason=reason))
                self._reject_counts[reason] = self._reject_counts.get(reason, 0) + 1
                continue
            if not world_up_ok(world_point, self._max_world_up):
                reason = (f'world_up {float(world_point[2]):.2f} '
                          f'> {self._max_world_up:.2f}')
                self._last_rejects.append({
                    'bbox': [round(float(v), 1) for v in
                             (det.x1, det.y1, det.x2, det.y2)],
                    'score': round(float(det.score), 3),
                    'reason': reason,
                })
                self._reject_counts[reason] = self._reject_counts.get(reason, 0) + 1
                continue
            detections.append(item)
            det_objects.append(det)
            worlds.append(world_point)

        if detections:
            self._detection_count += len(detections)
            self._last_detection_monotonic = now

        self._frame_size = (int(msg.width), int(msg.height))
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        self._sequence += 1
        payload = {
            'seq': self._sequence,
            'stamp': round(stamp, 3),
            'pose_age_s': (None if not pose_fresh
                           else round(float(pose_age), 3)),
            'pose_source': pose_source,
            'count': len(detections),
            'detections': detections,
            'rejected': self._last_rejects,
            'dino_latency_ms': (None if self._dino_latency_ms is None
                                else round(float(self._dino_latency_ms), 1)),
        }
        self._detections_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

        # 多帧关联：任务层只应对"确认目标"下手，避免单帧误报触发悬停。
        tracks = self._tracker.update(det_objects, stamp, worlds)
        track_payload = {
            'seq': self._sequence,
            'stamp': round(stamp, 3),
            'confirm_hits': self._confirm_hits,
            'tracks': [t.to_dict(self._confirm_hits) for t in tracks],
        }
        self._tracks_pub.publish(String(data=json.dumps(track_payload, ensure_ascii=False)))

        # 只发布“本帧刚更新”的 confirmed track：旧 track 不重发。
        # 这样 fresh 模式看到的是真实检测间隔；静态 open-loop 由任务层自己保持最后目标。
        fresh_confirmed = [t for t in tracks
                           if (t.hits >= self._confirm_hits
                               and t.world is not None
                               and t.last_seen >= stamp - 1e-6)]
        # 新 track 首次确认时做一次 Qwen 语义复核；失败/超时 fail-open。
        if self._verify_backend == 'qwen':
            for track in fresh_confirmed:
                if track.track_id in self._verified_tracks:
                    continue
                detection = self._find_detection(det_objects, track)
                if detection is not None:
                    self._verify_track(image, track, detection,
                                       depth_img, depth_size,
                                       position_enu, heading_enu, pose_fresh, pitch_up)
        confirmed_all = [t for t in fresh_confirmed
                         if t.track_id not in self._rejected_tracks]
        people = verified_people(confirmed_all, self._verified_tracks, stamp,
                                 self._confirm_hits, self._qwen_min_confidence)
        self._people_pub.publish(String(data=json.dumps({
            'seq': self._sequence, 'stamp': stamp, 'frame_id': 'map',
            'people': people, 'pose_source': pose_source,
            'static_mannequin': self._tracker.static_mannequin,
            'labels': self._target_prompts,
            'inference_ok': inference_ok and self._verify_backend == 'qwen',
        })))
        confirmed = confirmed_all
        if self._allow_bottom_people or self._compact_people or self._tracker.static_mannequin:
            # A track can switch between clipped and complete boxes. Apply the
            # same positive semantic check to both /people and /best throughout.
            verified_ids = {p['track_id'] for p in people}
            confirmed = [t for t in confirmed
                         if t.label.strip().lower() not in ('person', 'mannequin')
                         or t.track_id in verified_ids]
        label_filtered = 0
        if self._best_label:
            before = len(confirmed)
            confirmed = [t for t in confirmed if label_matches(t.label, self._best_label)]
            label_filtered = before - len(confirmed)
        if confirmed:
            best_track = max(confirmed, key=lambda t: (t.score, t.hits))
            self._publish_track(best_track, msg.header.stamp)
            self.get_logger().info(
                f'确认目标 track={best_track.track_id} hits={best_track.hits} '
                f'label={best_track.label} '
                f'world={[round(float(c), 2) for c in best_track.world]}',
                throttle_duration_sec=1.0)
        elif label_filtered:
            self.get_logger().info(
                f'confirmed track 不属于 selected label '
                f'{self._best_label!r}，不发布 best',
                throttle_duration_sec=2.0)
        elif fresh_confirmed:
            self.get_logger().warn(
                f'confirmed track 被语义复核拒绝：'
                f'{[t.track_id for t in fresh_confirmed]}',
                throttle_duration_sec=2.0)
        elif detections:
            self.get_logger().info(
                f'检测 {len(detections)} 个（待确认；无深度/位姿时不给世界点）',
                throttle_duration_sec=2.0)

    @staticmethod
    def _find_detection(detections, track):
        for det in detections:
            if (abs(float(det.x1) - float(track.bbox[0])) < 1e-6
                    and abs(float(det.y1) - float(track.bbox[1])) < 1e-6
                    and abs(float(det.x2) - float(track.bbox[2])) < 1e-6
                    and abs(float(det.y2) - float(track.bbox[3])) < 1e-6):
                return det
        return None

    def _verify_track(self, image, track, detection, depth_img, depth_size,
                      position_enu, heading_enu, pose_fresh, pitch_up) -> None:
        """对刚确认的 track 做一次 Qwen 语义复核（只调用一次/track）。"""
        if track.track_id in self._verified_tracks:
            return
        started = time.monotonic()
        if min(detection.width, detection.height) < self._verify_min_side:
            # 太小的 crop 对 VLM 不可靠；fail-open，避免误杀远距真目标。
            self._verify_counts['skipped'] += 1
            self._verified_tracks[track.track_id] = {
                'match': True, 'confidence': 0.0,
                'reason': 'bbox_too_small_skip', 'track_id': int(track.track_id)}
            self._last_verify = self._verified_tracks[track.track_id]
            return
        try:
            jpeg = crop_bgr_to_jpeg(
                image, (detection.x1, detection.y1, detection.x2, detection.y2),
                margin_ratio=self._verify_margin,
                quality=self._verify_quality,
                upscale_min_px=self._verify_upscale)
            verify_target = str(detection.label or self.get_parameter(
                'target_prompt').value)
            result = verify_crop(
                self._qwen_url, jpeg, verify_target,
                compact_people=(self._compact_people
                                and verify_target.strip().lower() in ('person', 'mannequin')),
                timeout_s=self._qwen_timeout)
        except Exception as exc:  # noqa: BLE001 - 复核服务异常 fail-open
            self._verify_counts['error'] += 1
            self._last_verify = {'error': f'{type(exc).__name__}: {exc}',
                                 'track_id': int(track.track_id),
                                 'latency_ms': round((time.monotonic() - started) * 1000.0, 1)}
            self._verified_tracks[track.track_id] = {'match': True, 'confidence': 0.0,
                                                     'reason': 'qwen_unavailable_fail_open'}
            self.get_logger().warn(
                f'Qwen 复核失败，fail-open：{type(exc).__name__}: {exc}',
                throttle_duration_sec=5.0)
            return
        result['verified'] = True
        result['track_id'] = int(track.track_id)
        # 如果 Qwen 给了目标 bbox，用它重新取深度/世界点。
        # 动机：2026-12-05 orange 实测 DINO 大框中心深度打到 28 m 背景，
        # 而真实 orange 在 43 m；Qwen 的 grounding bbox 更贴近目标。
        if bool(result.get('match')) and result.get('bbox'):
            try:
                crop_rect = crop_bounds(
                    image.shape[:2],
                    (detection.x1, detection.y1, detection.x2, detection.y2),
                    margin_ratio=self._verify_margin)
                qx1, qy1, qx2, qy2 = [float(v) for v in result['bbox']]
                crop_w = float(crop_rect[2] - crop_rect[0])
                crop_h = float(crop_rect[3] - crop_rect[1])
                bx1 = crop_rect[0] + qx1 / 1000.0 * crop_w
                by1 = crop_rect[1] + qy1 / 1000.0 * crop_h
                bx2 = crop_rect[0] + qx2 / 1000.0 * crop_w
                by2 = crop_rect[1] + qy2 / 1000.0 * crop_h
                img_h, img_w = image.shape[:2]
                bx1 = max(0.0, min(float(img_w - 1), bx1))
                by1 = max(0.0, min(float(img_h - 1), by1))
                bx2 = max(0.0, min(float(img_w), bx2))
                by2 = max(0.0, min(float(img_h), by2))
                if bx2 - bx1 >= 2.0 and by2 - by1 >= 2.0:
                    result['bbox_full'] = [round(v, 1) for v in (bx1, by1, bx2, by2)]
                    if (depth_img is not None and depth_size is not None
                            and position_enu is not None
                            and heading_enu is not None and pose_fresh):
                        dsu, dsv = scale_pixel(
                            bx1, by1, (img_w, img_h), depth_size)
                        deu, dev = scale_pixel(
                            bx2, by2, (img_w, img_h), depth_size)
                        depth = None
                        if self._use_bbox_depth_mode:
                            depth = depth_bbox_mode(
                                depth_img, (dsu, dsv, deu, dev),
                                stride=self._depth_mode_stride,
                                bin_width_m=self._depth_mode_bin,
                                min_points=self._depth_mode_min_points)
                        if depth is None:
                            depth = depth_patch_median(
                                depth_img, (dsu + deu) / 2.0,
                                (dsv + dev) / 2.0, self._depth_patch)
                        if depth is not None and self._min_depth <= depth <= self._max_depth:
                            u, v = (bx1 + bx2) / 2.0, (by1 + by2) / 2.0
                            world = pixel_to_world_enu(
                                u, v, depth, self._intrinsics,
                                heading_enu, position_enu, pitch_rad=pitch_up)
                            self._verified_world[track.track_id] = [
                                float(c) for c in world]
                            result['depth_m'] = round(float(depth), 3)
                            result['world_enu'] = [round(float(c), 2) for c in world]
                            result['world_source'] = 'qwen_bbox'
            except Exception as exc:  # noqa: BLE001 - bbox/深度坏掉不影响语义结果
                result['world_error'] = f'{type(exc).__name__}: {exc}'
        self._verified_tracks[track.track_id] = result
        self._last_verify = result
        rejected = (not bool(result.get('match'))
                    and float(result.get('confidence', 0.0))
                    >= self._qwen_min_confidence)
        if rejected:
            self._verify_counts['rejected'] += 1
            self._rejected_tracks.add(track.track_id)
            self.get_logger().warn(
                f'Qwen 复核拒绝 track={track.track_id} '
                f'confidence={result.get("confidence")}: {result.get("reason")}',
                throttle_duration_sec=2.0)
        else:
            self._verify_counts['ok'] += 1
            self.get_logger().info(
                f'Qwen 复核通过 track={track.track_id} '
                f'confidence={result.get("confidence")} '
                f'latency={result.get("latency_ms", 0):.0f}ms',
                throttle_duration_sec=2.0)

    def _publish_track(self, track, stamp_msg) -> None:
        # 世界点使用 detector 的目标深度（颜色掩码/bbox 主峰/中心 patch），
        # 不用 Qwen bbox 的一次性世界点覆盖：实测它仍可能打到背景。
        world = track.world
        if world is None:
            return
        stamp = float(stamp_msg.sec) + float(stamp_msg.nanosec) * 1e-9
        stamp_ns = int(stamp_msg.sec) * 1_000_000_000 + int(stamp_msg.nanosec)
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns <= 0 or age_s < 0:
            return
        self._last_detection_stamp = stamp
        self._last_best_monotonic = time.monotonic()
        pose = PoseStamped()
        pose.header.stamp = stamp_msg
        pose.header.frame_id = 'map'
        self._best_meta_pub.publish(String(data=json.dumps({
            'seq': self._sequence,
            'stamp': round(stamp, 3),
            'stamp_ns': stamp_ns,
            'age_s': round(age_s, 3),
            'width': self._frame_size[0],
            'height': self._frame_size[1],
            'hits': int(track.hits),
            'confirm_hits': int(self._confirm_hits),
            'entry_status': 'confirmed',
            'label': track.label,
            'score': round(float(track.score), 3),
            'bbox': [round(float(v), 1) for v in track.bbox],
            'world_source': 'target_depth',
            'verify': self._verified_tracks.get(track.track_id),
        }, ensure_ascii=False)))
        pose.pose.position.x = float(world[0])
        pose.pose.position.y = float(world[1])
        pose.pose.position.z = float(world[2])
        pose.pose.orientation.w = 1.0
        self._best_pub.publish(pose)

    def _publish_health(self) -> None:
        now = time.monotonic()
        frame_age = (None if self._last_image_monotonic is None
                     else max(0.0, now - self._last_image_monotonic))
        detection_age = (None if self._last_detection_monotonic is None
                         else max(0.0, now - self._last_detection_monotonic))
        best_age = (None if self._last_best_monotonic is None
                    else max(0.0, now - self._last_best_monotonic))
        if frame_age is None:
            state = 'waiting_camera'
        elif frame_age > self._max_frame_age:
            state = 'camera_stale'
        else:
            state = 'ok'
        payload = {
            'state': state,
            'detector': self._detector.__class__.__name__,
            'target_prompt': str(self.get_parameter('target_prompt').value),
            'target_prompts': list(self._target_prompts),
            'best_label': self._best_label,
            'max_world_up_m': self._max_world_up,
            'frame_age_s': (None if frame_age is None else round(frame_age, 2)),
            'last_detection_age_s': (None if detection_age is None
                                     else round(detection_age, 2)),
            'frames': int(self._frames),
            'detections': int(self._detection_count),
            'has_detected': int(self._last_detection_stamp is not None),
            'last_best_age_s': (None if best_age is None else round(best_age, 2)),
            'reject_counts': dict(self._reject_counts),
            'last_rejects': self._last_rejects,
            'dino_latency_ms': (None if self._dino_latency_ms is None
                                else round(float(self._dino_latency_ms), 1)),
            'verify_backend': self._verify_backend,
            'allow_bottom_people': self._allow_bottom_people,
            'compact_people_verify': self._compact_people,
            'max_input_age_s': self._max_input_age_s,
            'expired_inputs': self._expired_inputs,
            'static_mannequin': self._tracker.static_mannequin,
            'verify_counts': dict(self._verify_counts),
            'last_verify': self._last_verify,
        }
        self._health_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        if state == 'camera_stale':
            self.get_logger().warn(
                f'相机帧已过期 {frame_age:.1f}s（上限 {self._max_frame_age:.1f}s）',
                throttle_duration_sec=2.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VictimDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
