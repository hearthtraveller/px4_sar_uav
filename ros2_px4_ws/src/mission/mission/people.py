"""Observations only. Consume verified people during one area search."""

import math

from .executor_core import yaw_rate_to_target
from .search_evaluation import outside_distance


# Passive, explicitly stationary SITL mannequins only. The slowest recorded
# first verification was 2.057 s. Leave one 2.5 Hz camera period of headroom.
STATIC_MANNEQUIN_AGE_S = 2.5


def record_age_limit(params, default=2.0):
    """A legacy report without this opt-in keeps the original deadline."""
    if params.get('static_mannequin') is True:
        return STATIC_MANNEQUIN_AGE_S
    return default


class PeopleSurvey:
    def __init__(self, polygon, label, started, book, *, static_mannequin=False):
        self.static_mannequin = static_mannequin and label == 'mannequin'
        self.polygon = polygon
        self.label = label
        self.started = started
        self.last_stamp = started
        self.book = book
        self.reported = set()
        self.frames = 0
        self.rejected = 0

    def consume(self, frame, now, max_age, task_time):
        """Return first observations per finding and first outside sighting per track."""
        stamp = frame.get('stamp')
        seq = frame.get('seq')
        if (frame.get('frame_id') != 'map' or frame.get('pose_source') != 'camera'
                or frame.get('inference_ok') is not True
                or not isinstance(frame.get('labels'), list) or self.label not in frame['labels']
                or type(seq) is not int or not isinstance(frame.get('people'), list)
                or type(stamp) not in (float, int) or not self.last_stamp < stamp <= now
                or now - stamp > max_age):
            self.rejected += 1
            return []
        self.last_stamp = stamp
        self.frames += 1
        used, tracks, observations = set(), set(), []
        candidates = []
        for item in frame['people']:
            if not isinstance(item, dict):
                continue
            track = item.get('track_id')
            world = item.get('world_enu')
            confidence = item.get('verify_confidence')
            if (item.get('label') != self.label or item.get('confirmed') is not True
                    or type(track) is not int or track in tracks
                    or type(item.get('hits')) is not int or item['hits'] < 3
                    or type(confidence) not in (int, float) or not 0.5 <= confidence <= 1
                    or not isinstance(world, list) or len(world) != 3
                    or not all(type(v) in (float, int) and math.isfinite(v) for v in world)):
                continue
            first_seen = item.get('first_seen')
            if first_seen is not None and (
                    type(first_seen) not in (float, int) or not math.isfinite(first_seen)
                    or first_seen > stamp + 0.001):
                continue
            tracks.add(track)
            distance = outside_distance(world[:2], self.polygon)
            if distance is None:
                continue
            candidates.append((item, distance))

        # Reserve existing findings for the closest observations first. Keep
        # observations in their original order for consumers of this frame.
        existing = [f.world_enu for f in self.book.confirmed() if f.label == self.label]
        # Legacy publishers use a wider 3-D track gate. Only use the narrower
        # ground-plane merge if both the survey and detector opt in.
        horizontal = self.static_mannequin and frame.get('static_mannequin') is True

        def priority(index):
            item, distance = candidates[index]
            if distance != 0:
                return math.inf
            dims = 2 if horizontal else 3
            return min((math.dist(item['world_enu'][:dims], pos[:dims]) for pos in existing),
                       default=math.inf)

        for index in sorted(range(len(candidates)), key=priority):
            item, distance = candidates[index]
            world = item['world_enu']
            track = item['track_id']
            finding = None
            if distance == 0:
                finding = self.book.add_or_update(
                    label=self.label, world_enu=world, confidence=item['verify_confidence'],
                    priority='high' if self.label == 'person' else 'unknown',
                    t=task_time, step_type='search', frame_seq=seq,
                    ros_stamp_ns=round(stamp * 1e9), detector_hits=item['hits'],
                    exclude_ids=used, horizontal_radius_m=.6 if horizontal else None)
                used.add(finding.finding_id)
            key = ('inside', finding.finding_id) if finding else ('outside', track)
            if key not in self.reported:
                self.reported.add(key)
                observations.append((index, item, distance, finding))
        return [(item, distance, finding)
                for _, item, distance, finding in sorted(observations)]


class CenterLook:
    """Look into the rectangle at waypoint one, independently of detections."""

    def __init__(self, polygon, duration):
        self.east = sum(p[0] for p in polygon) / len(polygon)
        self.north = sum(p[1] for p in polygon) / len(polygon)
        self.duration = duration
        self.aligned_at = None

    def update(self, position, heading, now, max_rate):
        if heading is None or not math.isfinite(heading):
            self.aligned_at = None
            return 0.0, False
        bearing = math.atan2(self.north - position[1], self.east - position[0])
        rate, aligned = yaw_rate_to_target(heading, bearing, max_rate_rad_s=max_rate,
                                           tolerance_rad=math.radians(5))
        if not aligned:
            self.aligned_at = None
            return rate, False
        if self.aligned_at is None:
            self.aligned_at = now
        return 0.0, now - self.aligned_at >= self.duration
