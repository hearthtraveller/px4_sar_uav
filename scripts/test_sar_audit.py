"""Offline tests for supervisor evidence and blind trial labels."""
import pytest

from evaluate_occlusion import check_layout
from evaluate_watchdog import review


def test_blind_readback_must_match_every_case():
    layout = {'SAR_Blind_A1': {'target': None}, 'SAR_Blind_A2': {'target': [1, 2]}}
    rows = [dict(directory='A1', target=False, level='SAR_Blind_A1'),
            dict(directory='A2', target=True, reference=[1, 2], level='SAR_Blind_A2')]
    check_layout(rows, layout)
    for bad in [rows[:1], rows * 2, [rows[0], dict(rows[1], reference=[2, 1])],
                [dict(rows[0], directory='A2'), rows[1]]]:
        with pytest.raises(ValueError):
            check_layout(bad, layout)


@pytest.fixture
def landing():
    witness = [
        dict(t=10., event='heartbeat', phase='RUN:1:0'),
        dict(t=10.1, event='interrupt', armed=True, failsafe=False),
        dict(t=20.5, event='cmd', value='land_fast'),
        dict(t=23.6, event='cmd', value='land_fast'),
        dict(t=26.6, event='armed', value=False),
        dict(t=26.7, event='end', armed=False, failsafe=False),
    ]
    guard = ('心跳 /flight_heartbeat，超过 10 s 未更新\n'
             '[20.5] 监督层下发 land_fast：心跳已停\n'
             '[23.6] 监督层下发 land_fast：心跳已停')
    stack = ('[1.0] ground_contact\n[20.5] 快速降落：起始高度 2.0 m\n'
             '[24.3] ground_contact\n[26.5] 快速降落完成，强制上锁')
    return [witness, guard, stack, 'Takeoff detected\nDisarmed by external command',
            'armed=False nav=14 failsafe=False']


def test_first_contact_must_follow_descent(landing):
    result = review(*landing)
    assert result['requests'] == 2
    assert result['contact_s'] == 14.3
    assert result['disarmed_s'] == 16.6
    landing[2] = landing[2].replace('[24.3]', '[28.0]')
    with pytest.raises(ValueError):
        review(*landing)


@pytest.mark.parametrize('failure', ['rescue', 'manual', 'reset', 'armed', 'late_pulse'])
def test_do_not_credit_unverified_landings(landing, failure):
    if failure == 'rescue':
        landing[0].append(dict(event='fallback', t=21))
    elif failure == 'manual':
        landing[0][2]['value'] = 'land'
    elif failure == 'reset':
        landing[2] += '\n[23.6] 快速降落：起始高度 1.0 m'
    elif failure == 'armed':
        landing[-1] = 'armed=True nav=14 failsafe=False'
    else:
        landing[0].append(dict(t=19, event='heartbeat', phase='RUN:1:0'))
    with pytest.raises(ValueError):
        review(*landing)


def test_cd_pair_matches_scene_names():
    layout = {'SAR_Blind_C1': {'target': None}, 'SAR_Blind_D2': {'target': [1, 2]}}
    rows = [dict(directory='C1', target=False, level='SAR_Blind_C1'),
            dict(directory='D2', target=True, reference=[1, 2], level='SAR_Blind_D2')]
    check_layout(rows, layout)


def test_edge_audit_requires_same_frame_localization_and_verification():
    from audit_bottom_people import audit
    bbox = [400, 530, 480, 719]
    d = dict(label='mannequin', bbox=bbox, bottom_candidate=True, depth_source='bbox_mode',
             depth_m=6, world_enu=[-1.2, 10.2, .7])
    t = dict(track_id=2, label=d['label'], bbox=bbox, last_seen=12.)
    p = dict(track_id=2, hits=3, verify_confidence=.95, bbox=bbox)
    rows = [
        dict(topic='detections', data=dict(seq=7, stamp=12., pose_source='camera', detections=[d])),
        dict(topic='tracks', data=dict(seq=7, stamp=12., tracks=[t])),
        dict(topic='people', wall=14.1, data=dict(seq=7, stamp=12., people=[p])),
    ]
    assert audit(rows)['bottom_tracks'][2]['first_verified_seq'] == 7
    assert audit(rows)['published_people'][2]['over_2s'] == 1
    with pytest.raises(ValueError):
        audit(rows[:-1])
    for obj, field, invalid in [(d, 'depth_source', 'center_patch'), (d, 'depth_m', float('nan')),
                                (t, 'last_seen', 11.), (p, 'hits', 2), (p, 'verify_confidence', .1),
                                (rows[-1]['data'], 'stamp', 11.)]:
        original = obj[field]
        obj[field] = invalid
        with pytest.raises(ValueError):
            audit(rows)
        obj[field] = original


def test_short_exposure_replay_preserves_original_age_and_search_end():
    from replay_people_latency import replay

    target = dict(track_id=6, label='mannequin', hits=3, confirmed=True,
                  world_enu=[1., 1., .5], verify_confidence=.95)
    frame = dict(stamp=10., seq=109, labels=['mannequin'], people=[target],
                 pose_source='camera', frame_id='map', inference_ok=True)
    rows = [dict(wall=12.057, data=frame),
            dict(wall=12.259, data=dict(frame, seq=110, stamp=10.4))]
    args = (rows, [(0, 0), (3, 0), (3, 3), (0, 3)], 9., 13.)
    assert replay(*args, static=False)[0]['seq'] == 110
    assert not replay(*args, static=False, first_only=True)
    assert replay(*args, static=True, first_only=True)[0]['seq'] == 109
    assert not replay(*args, static=True, first_only=True, delay=.45)
    assert not replay(rows, args[1], 9., 12., static=True)


def test_multi_score_is_one_to_one_and_independent_of_detection_order():
    from evaluate_multi import pair_errors

    expected = [(-.45, 8), (.45, 8)]
    assert pair_errors(expected, [[.43, 8, 1], [-.42, 8, 1]]) == [.03, .02]
    assert pair_errors(expected, [[-.42, 8], [-.42, 8]]) is None
    assert pair_errors(expected, [[-.45, 8]]) is None
    assert pair_errors([], [[1, 2]]) is None
    assert pair_errors([], []) == []
