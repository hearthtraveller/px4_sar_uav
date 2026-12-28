"""多帧目标关联：把逐帧检测变成**确认目标**（track）。

为什么需要：单帧检测会抖、会误报；任务层需要的是"这个目标连续出现了 N 帧、
世界位置稳定"才值得悬停/报告。纯函数、不依赖 ROS，可用合成数据单测。

关联顺序（由强到弱）：
1. 两边都有世界坐标 → 世界距离 ≤ ``gate_m``；
2. 否则用 bbox IoU ≥ ``iou_gate``（没有深度时的退化路径）。
"""

from dataclasses import dataclass, field

import numpy as np


def label_matches(label, selected) -> bool:
    """label 选择：支持 'orange' 匹配 'orange ball'。"""
    label = str(label or '').strip().lower()
    selected = str(selected or '').strip().lower()
    if not selected:
        return True
    return label == selected or selected in label or label in selected


def world_up_ok(world, max_up_m) -> bool:
    """目标世界高度门：拒绝明显高于地面目标的假阳性。

    ``max_up_m <= 0`` 或 ``world is None`` 时不过滤（兼容旧行为）。
    """
    if world is None or max_up_m is None or float(max_up_m) <= 0.0:
        return True
    return float(world[2]) <= float(max_up_m)


def bbox_iou(a, b) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0:
        return 0.0
    area_a = max(0.0, ax2 - ax1) * max(0.0, ay2 - ay1)
    area_b = max(0.0, bx2 - bx1) * max(0.0, by2 - by1)
    union = area_a + area_b - inter
    return inter / union if union > 0 else 0.0


@dataclass
class Track:
    track_id: int
    world: np.ndarray = None
    last_seen: float = 0.0
    first_seen: float = 0.0
    hits: int = 0
    localized: bool = False
    label: str = 'target'
    score: float = 0.0
    bbox: tuple = (0.0, 0.0, 0.0, 0.0)
    history: list = field(default_factory=list)

    def to_dict(self, confirm_hits: int):
        return {
            'track_id': self.track_id,
            'label': self.label,
            'confirmed': self.hits >= confirm_hits,
            'hits': self.hits,
            'score': round(float(self.score), 3),
            'world_enu': (None if self.world is None
                          else [round(float(c), 2) for c in self.world]),
            'bbox': [round(float(v), 1) for v in self.bbox],
            'first_seen': round(float(self.first_seen), 3),
            'last_seen': round(float(self.last_seen), 3),
        }


class TargetTracker:
    def __init__(self, *, gate_m: float = 2.0, iou_gate: float = 0.2,
                 confirm_hits: int = 3, ttl_s: float = 2.0,
                 ema_alpha: float = 0.4, max_history: int = 100,
                 static_mannequin: bool = False):
        self.static_mannequin = static_mannequin
        self.gate_m = float(gate_m)
        self.iou_gate = float(iou_gate)
        self.confirm_hits = max(int(confirm_hits), 1)
        self.ttl_s = float(ttl_s)
        self.ema_alpha = float(ema_alpha)
        self.max_history = max(int(max_history), 1)
        self._tracks = []
        self._next_id = 1

    @property
    def tracks(self):
        return list(self._tracks)

    def confirmed(self):
        return [t for t in self._tracks if t.hits >= self.confirm_hits]

    def update(self, detections, stamp: float, world_points=None):
        """喂一帧检测，返回当前轨道列表（含未确认）。

        ``detections`` 需有 ``bbox``/``score``/``label`` 属性（``Detection`` 满足）；
        ``world_points`` 与 detections 等长，元素可为 None。
        """
        detections = list(detections)
        worlds = list(world_points) if world_points is not None else [None] * len(detections)
        # Drop expired associations before matching, even after a camera outage.
        self._tracks = [t for t in self._tracks if 0 <= stamp - t.last_seen <= self.ttl_s]
        used = set()
        pairs = list(zip(detections, worlds))
        if len(pairs) > 1 and self._tracks:
            # Claim the closest continuation before a neighboring newcomer can
            # inherit that person's ID and cached semantic decision.
            pairs.sort(key=self._person_priority)
        for detection, world in pairs:
            if self._static(detection) and (world is None or not np.isfinite(world).all()):
                # No image-only association with a previously verified static model.
                continue
            match = self._match(detection, world, used)
            if match is None:
                track = Track(track_id=self._next_id,
                              world=(None if world is None
                                     else np.array(world, dtype=float)),
                              last_seen=stamp,
                              first_seen=stamp, hits=1, localized=world is not None,
                              label=detection.label,
                              score=float(detection.score),
                              bbox=tuple(float(v) for v in
                                         (detection.x1, detection.y1,
                                          detection.x2, detection.y2)))
                track.history.append((stamp, None if world is None else np.array(world)))
                self._tracks.append(track)
                self._next_id += 1
                used.add(track.track_id)
                continue

            used.add(match.track_id)
            match.hits += 1
            match.localized = world is not None
            match.last_seen = stamp
            match.score = max(match.score * 0.8, float(detection.score))
            match.label = detection.label
            match.bbox = tuple(float(v) for v in
                               (detection.x1, detection.y1, detection.x2, detection.y2))
            if world is not None:
                if match.world is None:
                    match.world = np.array(world, dtype=float)
                else:
                    alpha = self.ema_alpha
                    match.world = (1.0 - alpha) * match.world + alpha * np.array(world)
            match.history.append((stamp, None if match.world is None else match.world.copy()))
            if len(match.history) > self.max_history:
                match.history = match.history[-self.max_history:]

        return self.tracks

    def _static(self, detection):
        return self.static_mannequin and detection.label.strip().lower() == 'mannequin'

    def _distance(self, detection, world, track):
        delta = track.world - world
        return float(np.linalg.norm(delta[:2] if self._static(detection) else delta))

    def _person_priority(self, pair):
        detection, world = pair
        label = detection.label.strip().lower()
        if label not in ('person', 'mannequin') or world is None:
            return float('inf')
        return min((self._distance(detection, world, t) for t in self._tracks
                    if t.world is not None and t.label.strip().lower() == label),
                   default=float('inf'))

    def _match(self, detection, world, used):
        best = None
        best_metric = None
        for track in self._tracks:
            if track.track_id in used:
                continue
            # 不同 label 不合并：多 prompt 时 orange/cone 可能在同一世界点
            # 附近同时被误检，必须保持独立 track。
            if (str(track.label).strip().lower()
                    != str(detection.label).strip().lower()):
                continue
            if track.world is not None and world is not None:
                # A partial box moves the model's estimated height. Match in
                # the ground plane, leaving separation for the 0.9 m pair.
                distance = self._distance(detection, world, track)
                gate = min(self.gate_m, .6) if self._static(detection) else self.gate_m
                if distance > gate:
                    continue
                metric = distance / gate
            else:
                iou = bbox_iou(track.bbox,
                               (detection.x1, detection.y1, detection.x2, detection.y2))
                if iou < self.iou_gate:
                    continue
                metric = 1.0 - iou
            if best_metric is None or metric < best_metric:
                best, best_metric = track, metric
        return best


def verified_people(tracks, checks, stamp, confirm_hits, min_confidence):
    """Only current, localized tracks with positive semantic evidence."""
    people = []
    for track in tracks:
        check = checks.get(track.track_id, {})
        if (track.label.strip().lower() not in ('person', 'mannequin')
                or not track.localized or track.world is None
                or not np.isfinite(track.world).all() or track.last_seen != stamp
                or track.hits < confirm_hits or check.get('match') is not True
                or not min_confidence <= check.get('confidence', 0.0) <= 1
                or check.get('verified') is not True):
            continue
        people.append(dict(track.to_dict(confirm_hits),
                           verify_confidence=check['confidence']))
    return people
