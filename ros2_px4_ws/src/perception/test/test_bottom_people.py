"""Regression for the SAR lower-edge exception. No ROS graph or network."""
from dataclasses import replace
import json
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from perception.detectors import Detection, filter_detection_gates
from perception.tracking import TargetTracker
from perception.victim_detector import VictimDetector


A1 = Detection(542.1, 530.5, 625.9, 719, .901, 'mannequin')


def test_small_bottom_box_still_obeys_other_gates():
    assert not filter_detection_gates([A1], 1280, 720)[0]
    for label in ('mannequin', 'person'):
        d = replace(A1, label=label)
        assert filter_detection_gates([d], 1280, 720, allow_bottom_people=True) == ([d], [])
        assert not filter_detection_gates([d], 1280, 720, allow_bottom_people=True,
                                          min_area_ratio=.02)[0]


@pytest.mark.parametrize('changes', [
    dict(label='cone'), dict(score=.79), dict(score=np.nan), dict(y1=620),
    dict(x1=3, x2=90), dict(x1=1190, x2=1277), dict(y1=1, y2=190),
    dict(x2=710), dict(y2=725), dict(x2=560),
])
def test_reject_side_top_corner_low_score_and_ambiguous_shapes(changes):
    d = replace(A1, **changes)
    assert filter_detection_gates([d], 1280, 720, allow_bottom_people=True) == (
        [], [(d, 'clipped_bbox')])


@pytest.mark.parametrize('mode', ['positive', 'no_depth', 'patch_only', 'fallback',
                                  'timeout', 'negative', 'weak'])
def test_bottom_box_pipeline(mode):
    detector = Mock()
    detector.detect.return_value = [A1]
    node = SimpleNamespace(
        _last_image_at=0, _max_rate_s=0, _intrinsics=None, _frames=0, _sequence=0,
        _detectors=[detector], _max_area_ratio=.5, _min_aspect=.15, _max_aspect=2.5,
        _reject_clipped=True, _edge_margin=5, _clip_min_area_ratio=.05,
        _allow_bottom_people=True, _reject_counts={}, _monitor=Mock(), _min_score=.4,
        _h_min_area=1, _use_color_mask=False, _use_bbox_depth_mode=True,
        _depth_mode_stride=2, _depth_mode_bin=.5, _depth_mode_min_points=8,
        _depth_patch=3, _min_depth=.2, _max_depth=50, _max_world_up=6,
        _detection_count=0, _detections_pub=Mock(), _tracks_pub=Mock(), _people_pub=Mock(),
        _tracker=TargetTracker(), _confirm_hits=3, _verify_backend='qwen',
        _verified_tracks={}, _rejected_tracks=set(), _qwen_min_confidence=.5,
        _target_prompts=['mannequin'], _best_label='mannequin', _publish_track=Mock(),
        _find_detection=VictimDetector._find_detection, get_logger=Mock())
    node._monitor.position_fresh.return_value = True

    def verify(image, track, *args):
        node._verified_tracks[track.track_id] = dict(
            verified=mode != 'timeout', match=mode != 'negative',
            confidence=.3 if mode == 'weak' else .95)

    node._verify_track = Mock(side_effect=verify)
    depth = np.full((720, 1280), 6.)
    if mode in ('no_depth', 'patch_only'):
        depth[:] = np.nan
        if mode == 'patch_only':
            depth[624:627, 583:586] = 6.
    for sec in range(1, 4):
        msg = SimpleNamespace(width=1280, height=720, header=SimpleNamespace(
            stamp=SimpleNamespace(sec=sec, nanosec=0)))
        VictimDetector._process_image(
            node, msg, None, depth, (1280, 720), np.array([0., 0., 3.5]), 0.,
            'px4_fallback' if mode == 'fallback' else 'camera', 0.)
        people = json.loads(node._people_pub.publish.call_args.args[0].data)['people']
        expected = mode == 'positive' and sec == 3
        assert bool(people) == expected
        assert node._publish_track.called == expected
    if mode in ('no_depth', 'patch_only', 'fallback'):
        assert not node._tracker.tracks
        assert node._reject_counts == {'bottom_missing_rgbd_pose': 3}
    else:
        node._verify_track.assert_called_once()


@pytest.mark.parametrize('stamp_ns,now_ns,age', [
    (10_000_000_005, 12_057_000_005, 2.057), (10_000_000_001, 10_000_000_000, None),
    (0, 100, None),
])
def test_best_meta_measures_source_to_publish_delay(stamp_ns, now_ns, age):
    from builtin_interfaces.msg import Time

    node = SimpleNamespace(
        get_clock=Mock(), _best_meta_pub=Mock(), _best_pub=Mock(),
        _sequence=1, _frame_size=(1280, 720), _confirm_hits=3, _verified_tracks={})
    node.get_clock().now.return_value.nanoseconds = now_ns
    track = SimpleNamespace(world=[1., 2., .5], track_id=7, hits=3, score=.9,
                            label='mannequin', bbox=(100, 100, 160, 250),
                            last_seen=stamp_ns / 1e9)
    stamp = Time(sec=stamp_ns // 10**9, nanosec=stamp_ns % 10**9)
    VictimDetector._publish_track(node, track, stamp)
    if age is None:
        node._best_pub.publish.assert_not_called()
        node._best_meta_pub.publish.assert_not_called()
    else:
        meta = json.loads(node._best_meta_pub.publish.call_args.args[0].data)
        assert meta['age_s'] == age and meta['stamp_ns'] == stamp_ns
        assert node._best_pub.publish.call_args.args[0].header.stamp == stamp


@pytest.mark.parametrize('delta,expect', [(0, True), (1, False), (-1, True)])
def test_queue_expiry_uses_camera_time_before_inference(delta, expect):
    from collections import deque

    clock = Mock()
    clock.now.return_value.nanoseconds = 10_800_000_000 + delta
    node = SimpleNamespace(
        _pending_images=deque([(10., 'image', 'rgb', 0)]),
        _depth_frames=[(10., 'depth', (640, 480))],
        _pose_frames=[(10., (0., 0., 0.), 0., 0.)],
        _pair_tolerance_s=.05, _max_input_age_s=.8, _expired_inputs=0,
        _closest_index=VictimDetector._closest_index, get_clock=lambda: clock,
        _process_image=Mock())
    VictimDetector._try_pair(node)
    assert node._process_image.called == expect
    assert node._expired_inputs == int(not expect)


def test_missing_stale_depth_does_not_block_next_complete_pair():
    from collections import deque

    clock = Mock()
    clock.now.return_value.nanoseconds = 13_100_000_000
    node = SimpleNamespace(
        _pending_images=deque([(10., 'old', 'old_rgb', 0), (13., 'new', 'rgb', 0)]),
        _depth_frames=[(13., 'depth', (640, 480))],
        _pose_frames=[(10., (1., 2., 3.), 0., 0.), (13., (4., 5., 6.), 0., 0.)],
        _pair_tolerance_s=.05, _max_input_age_s=.8, _expired_inputs=0,
        _closest_index=VictimDetector._closest_index, get_clock=lambda: clock,
        _process_image=Mock())
    VictimDetector._try_pair(node)
    node._process_image.assert_called_once_with(
        'new', 'rgb', 'depth', (640, 480), (4., 5., 6.), 0., 'camera', 0., 0.)
    assert node._expired_inputs == 1
