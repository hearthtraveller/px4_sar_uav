#!/usr/bin/env python3
"""Replay measured static detections in different visibility orders, without inference."""
import argparse
from itertools import permutations
import json
from pathlib import Path
import sys

for package in ('mission', 'perception'):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src' / package))

from evaluate_multi import pair_errors  # noqa: E402
from mission.findings import FindingsBook  # noqa: E402
from mission.people import PeopleSurvey  # noqa: E402
from perception.detectors import Detection  # noqa: E402
from perception.tracking import TargetTracker, verified_people  # noqa: E402


def replay(row, truth, order, scenario, *, legacy):
    """Each reveal lasts three frames. A reappearance after the TTL needs a new check."""
    by_box = {tuple(p['bbox']): p['verify_confidence'] for p in row['frame']['people']}
    dets = row['detections']
    if not len(truth) == len(by_box) == len(dets):
        raise ValueError('Requires a previously verified fixture with complete detections')
    options = {} if legacy else {'static_mannequin': True}
    tracker = TargetTracker(gate_m=2.5, confirm_hits=3, ttl_s=4., **options)
    book = FindingsBook(merge_radius_m=1., merge_revisits=True)
    area = PeopleSurvey([(-3, 5), (3, 5), (3, 11), (-3, 11)], 'mannequin', 0., book, **options)
    checks, owner, switches = {}, {}, set()
    source_by_bbox = {tuple(d['bbox']): i for i, d in enumerate(dets)}
    seq, stamp = 0, 1.
    stages = []
    for i, index in enumerate(order):
        # Newest detection first, the difficult case for greedy matching.
        stages.append(order[i::-1] if scenario == 'overlap' else (index,))
    if scenario == 'return':
        stages.append(order)
    for n, stage in enumerate(stages):
        if scenario == 'return' and n == len(order):
            stamp += 5.
        for _ in range(3):
            seq += 1
            selected = [dets[i] for i in stage]
            boxes = [Detection(*d['bbox'], d['score'], d['label']) for d in selected]
            tracks = tracker.update(boxes, stamp, [d['world_enu'] for d in selected])
            for t in tracks:
                if t.last_seen != stamp or t.hits < 3:
                    continue
                source = source_by_bbox[t.bbox]
                if owner.setdefault(t.track_id, source) != source:
                    switches.add(t.track_id)
                checks.setdefault(t.track_id, dict(match=True, verified=True,
                                                    confidence=by_box[t.bbox]))
            people = verified_people(tracks, checks, stamp, 3, .5)
            frame = dict(row['frame'], stamp=stamp, seq=seq, people=people,
                         static_mannequin=tracker.static_mannequin)
            area.consume(frame, stamp + .1, 2.5, stamp)
            stamp += .4
    refs = [p for p in truth if -3 <= p[0] <= 3 and 5 <= p[1] <= 11]
    errors = pair_errors(refs, [f.world_enu for f in book.confirmed()])
    return dict(scene=row['scene'], scenario=scenario, order=order, legacy=legacy,
                saved=len(book), switches=len(switches), checks=len(checks),
                errors_m=errors, passed=not switches and errors is not None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('preview', type=Path)
    parser.add_argument('layout', type=Path)
    parser.add_argument('--legacy', action='store_true')
    args = parser.parse_args()
    layout = json.loads(args.layout.read_text())
    rows = [json.loads(line) for line in args.preview.read_text().splitlines()]
    selected = [r for r in rows if r['index'] == 3 and len(layout[r['scene']]) >= 2]
    if sorted(r['scene'] for r in selected) != ['Group', 'NearPair', 'SplitPair']:
        raise ValueError('Missing or duplicate multi-person fixture')
    ok = True
    for row in selected:
        for scenario in ('overlap', 'sequential', 'return'):
            for order in permutations(range(len(row['detections']))):
                result = replay(row, layout[row['scene']], order, scenario, legacy=args.legacy)
                print(json.dumps(result, allow_nan=False))
                ok &= result['passed']
    return int(not ok)


if __name__ == '__main__':
    raise SystemExit(main())
