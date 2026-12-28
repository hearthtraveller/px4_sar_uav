import pytest

from mission.findings import FindingsBook
from mission.people import PeopleSurvey
from mission.task_spec import TaskError, TaskSpec, Step


def detection(track, east):
    return dict(label='mannequin', track_id=track, hits=3, confirmed=True,
                world_enu=[east, 8, 1], verify_confidence=0.92)


def frame(*people, stamp=11.0):
    return dict(frame_id='map', pose_source='camera', inference_ok=True,
                seq=3, stamp=stamp, people=list(people), labels=['mannequin'])


def survey():
    return PeopleSurvey([(-3, 5), (3, 5), (3, 11), (-3, 11)], 'mannequin', 10,
                        FindingsBook(merge_revisits=True))


def test_inside_outside_and_repeat():
    area = survey()
    items = [detection(1, 5), detection(2, 0)]
    outside, inside = area.consume(frame(*items), 11.5, 2, 1)
    assert outside[1:] == (2.0, None)
    assert inside[2].label == 'mannequin'
    assert area.consume(frame(*items, stamp=12), 12.1, 2, 2) == []
    assert len(area.book) == 1 and area.book.confirmed()[0].updates == 2


def test_simultaneous_neighbors_are_distinct_and_stable():
    area = survey()
    pair = [detection(1, 0), detection(2, 0.6)]
    assert len(area.consume(frame(*pair), 11.5, 2, 1)) == 2
    assert not area.consume(frame(*reversed(pair), stamp=13), 13.5, 2, 3)
    assert [f.updates for f in area.book.confirmed()] == [2, 2]


@pytest.mark.parametrize('bad', [
    dict(stamp=9), dict(stamp=10), dict(stamp=19), dict(stamp=float('nan')),
    dict(stamp=10.1), dict(pose_source='px4_fallback'), dict(inference_ok=False),
    dict(frame_id='other'), dict(people=None), dict(labels=['cone']), dict(labels=None),
])
def test_reject_bad_frames(bad):
    area = survey()
    payload = frame(detection(1, 2))
    payload.update(bad)
    assert not area.consume(payload, 12.5, 2, 1)
    assert not len(area.book) and area.rejected == 1


def test_skip_unverified_wrong_label_and_duplicate():
    area = survey()
    item = detection(1, 3)
    payload = frame(dict(item, confirmed=False), dict(item, label='person'),
                    dict(item, verify_confidence=0.1), dict(item, hits=2),
                    dict(item, world_enu=[float('nan'), 8, 0]), dict(item, first_seen=20),
                    dict(item, first_seen='invalid'), item, item)
    assert len(area.consume(payload, 11.2, 2, 1)) == 1
    assert not area.consume(payload, 11.5, 2, 2)
    assert area.book.confirmed()[0].updates == 1


def test_passive_survey_cannot_activate_acquire():
    step = Step('search', dict(record_people=True, acquire_target=True,
                               target={'kind': 'person'}, radius_m=2))
    with pytest.raises(TaskError, match='人员记录'):
        TaskSpec(steps=[Step('takeoff', {}), step, Step('land', {})]).validate()


def test_center_look_handles_both_sides_of_180_and_requires_continuous_dwell():
    import math
    from mission.people import CenterLook

    look = CenterLook([(-6, 5), (4, 5), (4, 10.5), (-6, 10.5)], 3)
    pos = (-6, 5, 3.5)
    for angle in (177.6, -177.7):
        assert look.update(pos, math.radians(angle), 10, 0.35) == (-0.35, False)
    angle = math.atan2(2.75, 5)
    assert look.update(pos, angle, 11, 0.35) == (0, False)
    assert look.update(pos, None, 12, 0.35) == (0, False)
    assert look.update(pos, angle, 13, 0.35) == (0, False)
    assert look.update(pos, angle, 15, 0.35) == (0, False)
    assert look.update(pos, angle, 16, 0.35) == (0, True)


@pytest.mark.parametrize('seconds', [-1, 16, float('nan'), None])
def test_center_look_invalid_duration(seconds):
    step = Step('search', dict(record_people=True, shape='rectangle',
                               target={'kind': 'person'}, first_center_look_s=seconds))
    with pytest.raises(TaskError, match='first_center_look_s'):
        TaskSpec(steps=[Step('takeoff', {}), step, Step('land', {})]).validate()


def test_neighbor_entering_first_in_list_does_not_steal_finding():
    area = survey()
    area.consume(frame(detection(1, -.45)), 11.1, 2, 1)
    pair = [detection(2, .45), detection(1, -.44)]
    new, = area.consume(frame(*pair, stamp=12.), 12.1, 2, 2)
    assert new[0]['track_id'] == 2
    assert new[2].world_enu[0] == pytest.approx(.45)
    assert area.book.confirmed()[0].world_enu[0] == pytest.approx(-.445)
    assert not area.consume(frame(*pair, stamp=13.), 13.1, 2, 3)
    assert len(area.book) == 2


@pytest.mark.parametrize('mission,detector,expected', [
    (True, True, 2), (False, True, 1), (True, False, 1),
])
def test_static_merge_requires_both_nodes(mission, detector, expected):
    area = PeopleSurvey([(-3, 5), (3, 5), (3, 11), (-3, 11)], 'mannequin', 10,
                        FindingsBook(merge_radius_m=1., merge_revisits=True),
                        static_mannequin=mission)
    for i, (x, z) in enumerate([(-.45, .91), (.45, .91), (-.44, .04)]):
        item = dict(detection(i+1, x), world_enu=[x, 8., z])
        f = dict(frame(item, stamp=11.+i), static_mannequin=detector)
        area.consume(f, 11.2+i, 2.5, i)
    assert len(area.book) == expected
