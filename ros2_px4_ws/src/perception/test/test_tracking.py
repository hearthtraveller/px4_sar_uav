"""多帧关联单测（合成检测，不需要 ROS）。"""

import numpy as np
import pytest

from perception.detectors import Detection
from perception.tracking import (TargetTracker, bbox_iou, label_matches,
                                 world_up_ok)


def _det(x1=0.0, y1=0.0, x2=10.0, y2=20.0, score=0.5, label='target'):
    return Detection(x1, y1, x2, y2, score=score, label=label)


def test_iou_identical_and_disjoint():
    assert bbox_iou((0, 0, 10, 10), (0, 0, 10, 10)) == pytest.approx(1.0)
    assert bbox_iou((0, 0, 10, 10), (20, 20, 30, 30)) == 0.0


def test_same_world_merges_and_confirms():
    tracker = TargetTracker(gate_m=2.0, confirm_hits=3)
    for index in range(3):
        tracks = tracker.update([_det()], stamp=index * 0.5,
                                world_points=[[1.0, 2.0, 0.0]])
        assert len(tracks) == 1
    assert len(tracker.confirmed()) == 1
    assert tracker.confirmed()[0].hits == 3
    assert tracker.confirmed()[0].world == pytest.approx([1.0, 2.0, 0.0])


def test_not_confirmed_before_hits():
    tracker = TargetTracker(confirm_hits=3)
    tracker.update([_det()], 0.0, [[1.0, 2.0, 0.0]])
    tracker.update([_det()], 0.5, [[1.0, 2.0, 0.0]])
    assert tracker.confirmed() == []


def test_far_target_creates_second_track():
    tracker = TargetTracker(gate_m=1.0)
    tracker.update([_det()], 0.0, [[0.0, 0.0, 0.0]])
    tracks = tracker.update([_det()], 0.5, [[5.0, 0.0, 0.0]])
    assert len(tracks) == 2


def test_ema_smooths_world_point():
    tracker = TargetTracker(gate_m=5.0, ema_alpha=0.5)
    tracker.update([_det()], 0.0, [[0.0, 0.0, 0.0]])
    tracks = tracker.update([_det()], 0.5, [[2.0, 0.0, 0.0]])
    assert tracks[0].world == pytest.approx([1.0, 0.0, 0.0])


def test_ttl_expires_track():
    tracker = TargetTracker(ttl_s=1.0)
    tracker.update([_det()], 0.0, [[0.0, 0.0, 0.0]])
    assert len(tracker.update([], 2.0)) == 0
    tracks = tracker.update([_det()], 2.1, [[0.0, 0.0, 0.0]])
    assert len(tracks) == 1
    assert tracks[0].track_id == 2


def test_bbox_only_association_without_world():
    tracker = TargetTracker(iou_gate=0.3)
    tracker.update([_det(0, 0, 10, 20)], 0.0, [None])
    tracks = tracker.update([_det(1, 1, 11, 21)], 0.5, [None])
    assert len(tracks) == 1
    assert tracks[0].world is None


def test_to_dict_reports_confirmed():
    tracker = TargetTracker(confirm_hits=2)
    tracker.update([_det()], 0.0, [[1.0, 2.0, 3.0]])
    tracks = tracker.update([_det()], 0.5, [[1.0, 2.0, 3.0]])
    payload = tracks[0].to_dict(2)
    assert payload['confirmed'] is True
    assert payload['world_enu'] == [1.0, 2.0, 3.0]
    assert payload['hits'] == 2


def test_different_labels_do_not_merge():
    tracker = TargetTracker(gate_m=2.0)
    tracker.update([_det(label='orange ball')], 0.0, [[1.0, 2.0, 0.0]])
    tracks = tracker.update([_det(label='cone')], 0.5, [[1.0, 2.0, 0.0]])
    assert len(tracks) == 2
    assert {track.label for track in tracks} == {'orange ball', 'cone'}


def test_label_matches_prefix_and_empty():
    assert label_matches('orange ball', 'orange ball')
    assert label_matches('orange ball', 'orange')
    assert label_matches('cone', 'cone')
    assert not label_matches('cone', 'orange')
    assert label_matches('anything', '')


def test_world_up_gate_rejects_high_false_positive():
    assert world_up_ok((1.0, 2.0, 1.5), 6.0)
    assert world_up_ok((1.0, 2.0, 6.5), 0.0)
    assert not world_up_ok((1.0, 2.0, 6.5), 6.0)
    assert world_up_ok(None, 6.0)


def test_outage_expires_track_before_association():
    tracker = TargetTracker(ttl_s=1)
    tracker.update([_det()], 0, [[0, 0, 0]])
    item, = tracker.update([_det()], 2, [[0, 0, 0]])
    assert (item.track_id, item.hits) == (2, 1)


def test_people_requires_current_depth_and_semantic_match():
    from perception.tracking import verified_people
    tracker = TargetTracker(confirm_hits=3)
    det = _det(label='person')
    for stamp in (1, 2, 3):
        tracks = tracker.update([det], stamp, [[0, 8, 1]])
    checks = {1: dict(match=True, confidence=0.91, verified=True)}
    assert len(verified_people(tracks, checks, 3, 3, 0.5)) == 1
    assert not verified_people(tracks, checks, 4, 3, 0.5)
    assert not verified_people(tracks, {}, 3, 3, 0.5)
    unchecked = {1: dict(match=True, confidence=0.99, bbox=None)}
    assert not verified_people(tracks, unchecked, 3, 3, 0.5)
    assert not verified_people(tracks, {1: dict(match=True, confidence=0)}, 3, 3, 0.5)
    tracker.update([det], 4, [None])
    assert not verified_people(tracks, checks, 4, 3, 0.5)


@pytest.mark.parametrize('reverse', [True, False])
def test_new_neighbor_cannot_take_cached_person_verification(reverse):
    from perception.tracking import verified_people
    tracker = TargetTracker(gate_m=2.5)
    known = _det(550, 300, 650, 450, label='mannequin')
    new = _det(620, 300, 720, 450, label='mannequin')
    for i in range(3):
        tracker.update([known], i, [[-.45, 8., .9]])
    pair = [(known, [-.44, 8., .9]), (new, [.45, 8., .9])]
    if reverse:
        pair.reverse()
    ds, ws = zip(*pair)
    tracks = tracker.update(ds, 3, ws)
    checks = {1: dict(verified=True, match=True, confidence=.98)}
    reported, = verified_people(tracks, checks, 3, 3, .5)
    assert reported['bbox'][0] == 550
    assert [t.hits for t in tracks] == [4, 1]


def test_static_neighbors_seen_in_disjoint_frames_require_separate_verification():
    from perception.tracking import verified_people
    t = TargetTracker(gate_m=2.5, static_mannequin=True, ttl_s=4.)
    d = _det(label='mannequin')
    for i in range(3):
        t.update([d], i, [[-.45, 8., .9]])
    checks = {1: dict(match=True, confidence=.95, verified=True)}
    # Even an identical 2D box must not transfer identity via missing depth.
    t.update([d], 2.5, [None])
    assert t.tracks[0].hits == 3
    for i in range(3, 6):
        tracks = t.update([d], i, [[.45, 8., .9]])
        assert verified_people(tracks, checks, i, 3, .5) == []
    assert [a.hits for a in t.tracks] == [3, 3]
    checks[2] = dict(match=True, confidence=.93, verified=True)
    assert [p['track_id'] for p in verified_people(tracks, checks, 5, 3, .5)] == [2]


@pytest.mark.parametrize('label,static,expected', [
    ('mannequin', True, 1), ('person', True, 2), ('mannequin', False, 2),
])
def test_only_explicit_static_mannequin_matches_despite_height_change(label, static, expected):
    t = TargetTracker(gate_m=.6, static_mannequin=static)
    d = _det(label=label)
    t.update([d], 1., [[.1, 8., .1]])
    t.update([d], 2., [[.16, 8., .95]])
    assert len(t.tracks) == expected
