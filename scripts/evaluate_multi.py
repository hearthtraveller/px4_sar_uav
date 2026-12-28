#!/usr/bin/env python3
"""Read-only scoring for the UE4 multi-person fixtures. No inference or flight."""
import argparse
from itertools import permutations
import json
import math
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src/mission'))
from mission.search_evaluation import outside_distance  # noqa: E402


def pair_errors(reference, observed, tolerance=.4):
    """One-to-one horizontal match, bounded to the small static benchmark."""
    if len(reference) > 3 or len(reference) != len(observed):
        return None
    errors = min(([math.dist(r, p[:2]) for r, p in zip(reference, assignment)]
                  for assignment in permutations(observed)), key=lambda a: max(a, default=0.))
    if not all(math.isfinite(d) and d <= tolerance for d in errors):
        return None
    return [round(d, 3) for d in errors]


def preview(path, layout):
    groups = {key: [] for key in layout}
    for line in path.read_text().splitlines():
        row = json.loads(line)
        groups[row['scene']].append(row)
    for name, rows in groups.items():
        if [r['index'] for r in rows] != [1, 2, 3, 4, 5]:
            raise ValueError('Missing preview frames: ' + name)
        expected = layout[name]
        inside = [p for p in expected if -3 <= p[0] <= 3 and 5 <= p[1] <= 11]
        ids = None
        ok = all(r['passed'] for r in rows)
        for row in rows[2:]:
            people = row['frame']['people']
            current = sorted(p['track_id'] for p in people)
            if ids is None:
                ids = current
            errors = pair_errors(expected, [p['world_enu'] for p in people])
            ok &= (errors is not None and ids == current and len(set(ids)) == len(ids)
                   and pair_errors(inside, row['positions']) is not None)
        yield dict(scene=name, passed=ok, first_age_s=rows[2]['age_s'],
                   first_inside=rows[2]['inside'], final_inside=rows[-1]['inside'],
                   errors_m=pair_errors(inside, rows[-1]['positions']))


def flight(root, scene, layout):
    folder = root / scene
    if f'LoadMap: /Game/SAR/SAR_{scene}?' not in (folder / 'ue.log').read_text(errors='replace'):
        raise ValueError('Unexpected map')
    mission = (folder / 'mission.log').read_text()
    report, = re.findall(r'report_path:=(\S+\.jsonl)', mission)
    start, = re.findall(r'\[([\d.]+)\] \[task_executor\]: 执行 step \d+/\d+：search', mission)
    start = float(start)
    path = root.parent / 'tasks' / Path(report).name
    events = [json.loads(line) for line in path.read_text().splitlines()]

    def one(kind):
        item, = [e for e in events if e['event'] == kind]
        return item

    plan, summary, coverage, done = map(one, ['search_plan', 'people_summary',
                                              'search_coverage', 'done'])
    wp = [e['index'] for e in events if e['event'] == 'search_waypoint']
    if (not plan['static_mannequin'] or done['armed'] or done.get('forced')
            or any(e['event'] == 'abort' for e in events)
            or wp != list(range(1, plan['waypoints'] + 1))
            or not re.search('armed=False .*failsafe=False', (folder / 'after.log').read_text())):
        raise ValueError('Flight completion or disarm not established')
    frames = {}
    for line in (folder / 'perception.log').read_text().splitlines():
        if line.startswith('{'):
            msg = json.loads(line)
            if msg['topic'] == 'people':
                f = msg['data']
                if f['seq'] in frames:
                    raise ValueError('Duplicate perception frame')
                frames[f['seq']] = f
    confirmed = [e for e in events if e['event'] == 'target_confirmed']
    end = start + summary['t'] - plan['t']
    if not summary['frames'] or not any(
            start < f['stamp'] < end and f['inference_ok'] and f['pose_source'] == 'camera'
            and f['labels'] == ['mannequin'] for f in frames.values()):
        raise ValueError('Missing observations')
    for e in confirmed:
        frame = frames[e['frame_seq']]
        p, = [p for p in frame['people'] if p['track_id'] == e['track_id']]
        if (not start < frame['stamp'] <= end or not frame['inference_ok']
                or frame['pose_source'] != 'camera' or p['label'] != 'mannequin'
                or abs(frame['stamp'] + e['detection_age_s'] - start - (e['t'] - plan['t'])) > .1
                or e['world_enu'] != p['world_enu'] or p['hits'] < 3
                or not .5 <= p['verify_confidence'] <= 1 or not p['confirmed']
                or not 0 <= e['detection_age_s'] <= e['record_max_age_s'] == 2.5):
            raise ValueError('Invalid confirmation')
    inside = [e for e in confirmed if e['finding_id'] is not None]
    expected = [p for p in layout[scene] if outside_distance(p, plan['polygon']) == 0]
    first = pair_errors(expected, [e['world_enu'] for e in inside])
    final = pair_errors(expected, [f['world_enu'] for f in done['findings']])
    passed = (first is not None and final is not None and len(confirmed) == len(expected)
              and len({e['finding_id'] for e in inside}) == len(inside)
              and not any(f.get('discarded') for f in done['findings'])
              and {e['finding_id'] for e in inside} == {f['finding_id'] for f in done['findings']}
              and coverage['observed_cells'] == coverage['total_cells'] > 0)
    return dict(scene=scene, passed=passed, report=path.name, waypoints=len(wp),
                coverage=[coverage['observed_cells'], coverage['total_cells']],
                frames=summary['frames'], rejected=summary['rejected_frames'],
                inside=len(inside), outside=len(confirmed)-len(inside), saved=len(done['findings']),
                new=sum(e.get('tracked_before_search') is False for e in inside),
                first_errors_m=first, final_errors_m=final,
                sequences=[e['frame_seq'] for e in inside],
                positions=[e['world_enu'] for e in inside])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--preview', type=Path)
    parser.add_argument('--flight', choices=['Group', 'Decoys'], action='append')
    args = parser.parse_args()
    layout = json.loads((args.root / 'layout.json').read_text())
    if not args.preview and not args.flight:
        parser.error('select --preview or --flight')
    rows = list(preview(args.preview, layout)) if args.preview else []
    rows.extend(flight(args.root, scene, layout) for scene in args.flight or [])
    for row in rows:
        print(json.dumps(row, allow_nan=False))
    return int(not all(r['passed'] for r in rows))


if __name__ == '__main__':
    raise SystemExit(main())
