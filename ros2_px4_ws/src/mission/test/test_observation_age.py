"""Use actual callbacks with a controlled clock, no ROS graph or flight."""
import json
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped
import pytest
from std_msgs.msg import String

from mission.findings import FindingsBook
from mission.people import PeopleSurvey
from mission.task_executor import PHASE_RUN, TaskExecutor
from mission.task_spec import Step, TaskError, TaskSpec


def step(**extra):
    return Step('search', dict(dict(record_people=True, shape='rectangle',
                                    width_m=10., height_m=5.5, spacing_m=5.5,
                                    target=dict(kind='person', label='mannequin')),
                               **extra))


def validate(search):
    return TaskSpec(steps=[Step('takeoff', {}), search, Step('land', {})]).validate()


@pytest.mark.parametrize('bad', [
    dict(static_mannequin=1), dict(static_mannequin='true'),
    dict(static_mannequin=True, record_people=False),
    dict(static_mannequin=True, target=dict(kind='person', label='person')),
    dict(static_mannequin=True, acquire_target=True),
])
def test_deadline_never_applies_to_acquisition_or_unmarked_people(bad):
    with pytest.raises(TaskError):
        validate(step(**bad))


def driver(age_ns):
    clock = Mock()
    clock.now.return_value.nanoseconds = 10_000_000_000 + age_ns
    return SimpleNamespace(_phase=PHASE_RUN, _hold_on_target=True, _people_task=False,
                           _max_target_age=2., get_clock=lambda: clock, _report=Mock(),
                           _best_meta={'age_s': 0.0}, _last_stale_target_report_at=-2.,
                           _last_confirmed_target=None, _search_lost_hold_until=0.,
                           _hold_once_per_step=True, _target_hold_count=1,
                           _current_step=lambda: Step('search', {'acquire_target': True}),
                           _last_target_report_at=None, _target_world=None)


@pytest.mark.parametrize('age_ns,accept', [
    (2_057_000_000, False), (2_000_000_001, False), (2_000_000_000, True),
    (-1, False), (0, True),
])
def test_best_uses_own_stamp_even_if_meta_arrives_late(age_ns, accept):
    n = driver(age_ns)
    msg = PoseStamped()
    msg.header.stamp.sec = 10
    msg.pose.position.x = 1.
    n._best_meta = {'age_s': 99 if accept else 0, 'stamp_ns': 5}
    TaskExecutor._on_best(n, msg)
    assert (n._last_target_report_at is not None) == accept
    assert (n._target_world is not None) == accept
    if not accept:
        assert n._report.call_args.args[0] == 'target_stale_ignored'


def test_best_without_stamp_does_not_refresh():
    n = driver(0)
    n.get_clock().now.return_value.nanoseconds = 100
    TaskExecutor._on_best(n, PoseStamped())
    assert n._target_world is None


@pytest.mark.parametrize('static,age_ns,accept', [
    (False, 2_057_000_000, False), (True, 2_057_000_000, True),
    (True, 2_500_000_000, True), (True, 2_500_000_001, False), (True, -1, False),
])
def test_passive_callback_never_refreshes_control(static, age_ns, accept):
    n = driver(age_ns)
    s = step(static_mannequin=static)
    validate(s)
    n._current_step = lambda: s
    n._people_task = True
    n._now_t = lambda: 5.
    n._survey = PeopleSurvey([(0, 0), (3, 0), (3, 3), (0, 3)],
                             'mannequin', 8., FindingsBook(merge_revisits=True))
    p = dict(track_id=6, hits=3, confirmed=True, verify_confidence=.95,
             label='mannequin', world_enu=[1, 2, .1])
    payload = dict(frame_id='map', pose_source='camera', inference_ok=True,
                   seq=109, stamp=10., people=[p], labels=['mannequin'])
    TaskExecutor._on_people(n, String(data=json.dumps(payload)))
    assert len(n._survey.book) == int(accept)
    if accept:
        assert n._report.call_args_list[0].kwargs['record_max_age_s'] == 2.5
    assert n._target_world is None and n._last_target_report_at is None
