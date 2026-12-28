#!/usr/bin/env python3
"""Offline replay of recorded people messages. No images, ROS graph or network."""
import argparse
import json
from pathlib import Path
import re
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src/mission'))

from mission.findings import FindingsBook  # noqa: E402
from mission.people import PeopleSurvey, record_age_limit  # noqa: E402


def replay(messages, polygon, start, end, *, static, first_only=False, delay=0.0):
    """Limit each track to its first verified observation, without fabricating hits."""
    book = FindingsBook(merge_radius_m=1, merge_revisits=True)
    survey = PeopleSurvey(polygon, 'mannequin', start, book)
    limit = record_age_limit({'static_mannequin': static})
    seen = set()
    recorded = []
    for msg in messages:
        frame = msg['data']
        now = msg['wall'] + delay
        if not start <= now < end:
            continue
        if first_only:
            visible = [p for p in frame['people'] if p['track_id'] not in seen]
            seen.update(p['track_id'] for p in visible)
            frame = dict(frame, people=visible)
        for target, _, finding in survey.consume(frame, now, limit, now - start):
            if finding:
                recorded.append(dict(seq=frame['seq'], track=target['track_id'],
                                     age_s=round(now - frame['stamp'], 3),
                                     world=target['world_enu']))
    return recorded


def analyze(folder, reports):
    log = (folder / 'mission.log').read_text()
    report, = re.findall(r'report_path:=.*?/(report_[0-9-]+\.jsonl)', log)
    start, = re.findall(r'\[([\d.]+)\] \[task_executor\]: 执行 step \d+/\d+：search', log)
    start = float(start)
    events = [json.loads(s) for s in (reports / report).read_text().splitlines()]
    plan, = [e for e in events if e['event'] == 'search_plan']
    summary, = [e for e in events if e['event'] == 'people_summary']
    end = start + summary['t'] - plan['t']
    messages, detections = [], {}
    with (folder / 'perception.log').open() as f:
        for line in f:
            if not line.startswith('{'):
                continue
            msg = json.loads(line)
            if msg['topic'] == 'people':
                messages.append(msg)
            elif msg['topic'] == 'detections':
                detections[msg['data']['seq']] = msg
    if not messages or not any(start <= m['wall'] < end for m in messages):
        raise ValueError('No search observations')
    result = dict(directory=folder.name, report=report)
    for key, static in [('legacy', False), ('stationary', True)]:
        for first in (False, True):
            result[key + ('_first_only' if first else '')] = replay(
                messages, plan['polygon'], start, end, static=static, first_only=first)
    result['first_only_delay_sweep'] = {
        str(ms): [len(replay(messages, plan['polygon'], start, end, static=static,
                             first_only=True, delay=ms / 1000.)) for static in (False, True)]
        for ms in (0, 200, 400, 600, 1000)}
    for msg in messages:
        frame = msg['data']
        if start <= msg['wall'] < end and frame['people']:
            d = detections.get(frame['seq'])
            if d is not None and abs(d['data']['stamp'] - frame['stamp']) < .001:
                result['timing'] = dict(
                    seq=frame['seq'], dino_ms=d['data']['dino_latency_ms'],
                    detection_s=round(d['wall'] - frame['stamp'], 3),
                    verification_and_transport_s=round(msg['wall'] - d['wall'], 3),
                    total_s=round(msg['wall'] - frame['stamp'], 3))
            break
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    parser.add_argument('--reports', type=Path, default=Path('logs/tasks'))
    args = parser.parse_args()
    for folder in args.folders:
        print(json.dumps(analyze(folder, args.reports), allow_nan=False))


if __name__ == '__main__':
    main()
