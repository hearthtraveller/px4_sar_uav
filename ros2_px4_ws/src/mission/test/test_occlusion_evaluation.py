"""Synthetic fixtures for the paired single-target benchmark."""

import pytest

from mission.occlusion_evaluation import evaluate_trial


@pytest.fixture
def sample():
    events = [
        dict(event='task_accepted'),
        dict(event='search_plan', step=1, t=2, waypoints=1,
             polygon=[[0, 0], [5, 0], [5, 6], [0, 6]]),
        dict(event='search_waypoint', index=1),
        dict(event='target_confirmed', step_type='search', step=1, t=6.5,
             finding_id=1, world_enu=[2, 3, 1], tracked_before_search=False,
             label='mannequin', frame_seq=7, track_id=9, detection_age_s=0.5),
        dict(event='people_summary', frames=2, rejected_frames=0, t=9),
        dict(event='search_coverage', observed_cells=10, total_cells=10),
        dict(event='done', armed=False, findings=[dict(finding_id=1)]),
    ]
    frames = [dict(stamp=104, seq=7, inference_ok=True, labels=['mannequin'],
                   people=[dict(track_id=9, first_seen=103, world_enu=[2, 3, 1],
                                label='mannequin')])]
    return events, frames


def test_evidence_times_are_distinct(sample):
    result = evaluate_trial(*sample, 100, [2, 3.2], 102.6)
    assert result['outcome'] == 'hit'
    assert result['error_m'] == 0.2
    assert result['visible_s'] == 2.6
    assert result['first_track_s'] == 3
    assert result['confirm_s'] == 4.5
    assert result['visible_to_confirm_s'] == 1.9


def test_empty_and_missed_are_distinct(sample):
    events, frames = sample
    assert evaluate_trial(events, frames, 100)['outcome'] == 'false_alarm'
    events.pop(3)
    events[-1]['findings'] = []
    frames[0]['people'] = []
    assert evaluate_trial(events, frames, 100)['outcome'] == 'clear'
    assert evaluate_trial(events, frames, 100, [2, 3], 102)['outcome'] == 'miss'
    assert evaluate_trial(events, frames, 100, [2, 3])['outcome'] == 'no_visible_frame'
    assert evaluate_trial(events, [], 100)['outcome'] == 'missing_data'


@pytest.mark.parametrize('change', ['abort', 'missing_waypoint', 'armed', 'no_done'])
def test_incomplete_runs_do_not_count(sample, change):
    events, frames = sample
    if change == 'abort':
        events.append(dict(event='abort'))
    elif change == 'missing_waypoint':
        events.pop(2)
    elif change == 'armed':
        events[-1]['armed'] = True
    else:
        events.pop()
    assert evaluate_trial(events, frames, 100, [2, 3], 102)['outcome'] == 'incomplete'


def test_no_lookahead_from_preexisting_or_delayed_track(sample):
    assert evaluate_trial(*sample, 100, [2, 3], 99)['outcome'] == 'previsible'
    assert evaluate_trial(*sample, 100, [2, 3], 105)['outcome'] == 'inconsistent_history'
    sample[1][0]['people'][0]['first_seen'] = 99
    assert evaluate_trial(*sample, 100, [2, 3], 101)['outcome'] == 'inconsistent_history'


def test_reject_cross_run_mismatch(sample):
    with pytest.raises(ValueError, match='in-area'):
        evaluate_trial(*sample, 100, [9, 9], 102)
    sample[1][0]['stamp'] = 104.4
    with pytest.raises(ValueError, match='disagree'):
        evaluate_trial(*sample, 100, [2, 3], 102)


def test_static_mannequin_age_opt_in_is_not_retroactive(sample):
    events, frames = sample
    events[3].update(t=8.057, detection_age_s=2.057)
    with pytest.raises(ValueError, match='disagree'):
        evaluate_trial(events, frames, 100, [2, 3], 102)
    events[1]['static_mannequin'] = True
    assert evaluate_trial(events, frames, 100, [2, 3], 102)['outcome'] == 'hit'
    events[3].update(t=8.501, detection_age_s=2.501)
    with pytest.raises(ValueError, match='disagree'):
        evaluate_trial(events, frames, 100, [2, 3], 102)
