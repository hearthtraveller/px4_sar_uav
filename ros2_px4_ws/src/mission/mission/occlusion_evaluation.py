"""Offline evaluation of one area search with zero or one annotated mannequin."""

import math

from .people import record_age_limit
from .search_evaluation import evaluate_searches, outside_distance


def evaluate_trial(events, frames, search_stamp, reference=None, visible_stamp=None):
    """Compare first valid in-area confirmations with an independent RGB annotation.

    Times are relative to search start. The source stamp plus detection age gives
    the mission receipt time, including inference and transport.
    """
    plans = [e for e in events if e['event'] == 'search_plan']
    if len(plans) != 1 or len([e for e in events if e['event'] == 'task_accepted']) != 1:
        raise ValueError('Expected one task with one search')
    plan, = plans
    region, = evaluate_searches(events)
    if not region['polygon'] or not math.isfinite(search_stamp):
        raise ValueError('Missing area or search time')
    if reference is not None:
        if (len(reference) != 2 or not all(math.isfinite(x) for x in reference)
                or outside_distance(reference, region['polygon']) != 0):
            raise ValueError('Expected an in-area reference point')
    if visible_stamp is not None and (reference is None or not math.isfinite(visible_stamp)):
        raise ValueError('Invalid visibility annotation')

    def single(name):
        values = [e for e in events if e['event'] == name]
        if len(values) > 1:
            raise ValueError(f'Duplicate event {name}')
        return values[0] if values else {}

    done = single('done')
    summary = single('people_summary')
    coverage = single('search_coverage')
    waypoints = [e['index'] for e in events if e['event'] == 'search_waypoint']
    complete = (done.get('armed') is False and not done.get('forced')
                and not any(e['event'] == 'abort' for e in events)
                and waypoints == list(range(1, plan['waypoints'] + 1)))
    result = dict(completed=complete, waypoints=len(waypoints), total=plan['waypoints'],
                  observed_cells=coverage.get('observed_cells'), cells=coverage.get('total_cells'),
                  frames=summary.get('frames'), rejected=summary.get('rejected_frames'),
                  inside=region['inside'], outside=region['outside'], new=region['new_inside'],
                  saved=len(done.get('findings', [])), outcome='incomplete')
    if not complete:
        return result
    if not summary.get('frames') or not frames or not coverage or 'findings' not in done:
        return dict(result, outcome='missing_data')
    end = search_stamp + summary['t'] - plan['t']
    if not any(search_stamp < f['stamp'] <= end and f.get('inference_ok') is True
               and 'mannequin' in f.get('labels', []) for f in frames):
        return dict(result, outcome='missing_data')
    if reference is None:
        return dict(result, outcome='false_alarm' if result['saved'] or region['inside']
                    else 'clear')
    if visible_stamp is None or visible_stamp >= end:
        return dict(result, outcome='no_visible_frame')
    result['visible_s'] = round(visible_stamp - search_stamp, 3)
    if visible_stamp <= search_stamp or any(
            f['stamp'] <= search_stamp and any(
                p['label'] == 'mannequin' and math.dist(p['world_enu'][:2], reference) <= 1.0
                for p in f['people']) for f in frames):
        return dict(result, outcome='previsible')
    by_seq = {f['seq']: f for f in frames}
    if len(by_seq) != len(frames):
        raise ValueError('Non-unique perception sequence')
    valid = {c['finding_id'] for c in region['confirmations']
             if c['location'] == 'inside' and c['first_confirmation']}
    saved = {f['finding_id'] for f in done.get('findings', []) if not f.get('discarded')}
    eligible = valid & saved
    for e in events:
        if (e['event'] != 'target_confirmed' or e.get('step') != plan['step']
                or e.get('finding_id') not in eligible or e.get('label') != 'mannequin'
                or e.get('tracked_before_search') is not False):
            continue
        error = math.dist(e['world_enu'][:2], reference)
        if error > 1.0:
            continue
        frame = by_seq.get(e['frame_seq'])
        if not frame:
            raise ValueError('Missing confirmation frame')
        track, = [p for p in frame['people'] if p['track_id'] == e['track_id']]
        receipt = frame['stamp'] + e['detection_age_s']
        if (track['world_enu'] != e['world_enu'] or track['label'] != e['label']
                or not 0 <= e['detection_age_s'] <= record_age_limit(plan)
                or not math.isfinite(receipt) or not math.isfinite(track['first_seen'])
                or abs(receipt - search_stamp - (e['t'] - plan['t'])) > 0.1):
            raise ValueError('Task and perception records disagree')
        if (track['first_seen'] + 0.001 < visible_stamp
                or track['first_seen'] > frame['stamp'] + 0.001
                or frame['stamp'] < visible_stamp or receipt > end + 0.1):
            return dict(result, outcome='inconsistent_history')
        return dict(result, outcome='hit', track_id=e['track_id'], frame_seq=e['frame_seq'],
                    source_stamp=frame['stamp'],
                    first_track_s=round(track['first_seen'] - search_stamp, 3),
                    confirm_s=round(receipt - search_stamp, 3),
                    visible_to_confirm_s=round(receipt - visible_stamp, 3),
                    point=e['world_enu'][:2], error_m=round(error, 3))
    return dict(result, outcome='miss')
