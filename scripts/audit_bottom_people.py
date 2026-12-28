#!/usr/bin/env python3
"""Compare historical rejected mannequin boxes and audit new RGB-D candidates."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src/perception'))

from perception.detectors import Detection, filter_detection_gates  # noqa: E402


def historical(messages):
    """Health is sampled. Count a given rejected box at most once per frame."""
    boxes = set()
    for msg in messages:
        if msg['topic'] != 'health':
            continue
        data = msg['data']
        if data['target_prompts'] != ['mannequin']:
            raise ValueError('Expected the single mannequin prompt')
        for row in data['last_rejects']:
            if row['reason'] == 'clipped_bbox':
                boxes.add((data['frames'], Detection(*row['bbox'], row['score'], 'mannequin')))
    if not boxes:
        raise ValueError('No sampled clipped boxes')
    # Historical front RGB resolution in sar_sitl_61.json.
    eligible, _ = filter_detection_gates(
        [box for _, box in boxes], 1280, 720, allow_bottom_people=True)
    return dict(sampled_clipped=len(boxes), eligible=len(eligible))


def audit(messages):
    """Link each newly admitted box to a track in the same perception frame."""
    frames = {}
    reports = {}
    for msg in messages:
        topic = msg['topic']
        if topic not in ('detections', 'tracks', 'people'):
            continue
        data = msg['data']
        frame = frames.setdefault(data['seq'], {})
        if topic in frame:
            raise ValueError('Duplicate perception sequence')
        frame[topic] = data
        if topic == 'people' and data['people']:
            age = msg['wall'] - data['stamp']
            if not math.isfinite(age):
                raise ValueError('Invalid observation age')
            for person in data['people']:
                entry = reports.setdefault(person['track_id'], dict(
                    first_seq=data['seq'], first_age_s=round(age, 3),
                    frames=0, over_2s=0))
                entry['frames'] += 1
                entry['over_2s'] += int(age > 2.)
    seen = {}
    if not any('detections' in v for v in frames.values()):
        raise ValueError('Detection log required')
    for seq, frame in sorted(frames.items()):
        data = frame.get('detections', {})
        for d in data.get('detections', []):
            if not d.get('bottom_candidate'):
                continue
            if 'tracks' not in frame or 'people' not in frame:
                raise ValueError(f'Incomplete bottom candidate record at {seq}')
            if (data['pose_source'] != 'camera' or d['depth_source'] != 'bbox_mode'
                    or not d['world_enu'] or not all(map(math.isfinite, d['world_enu']))
                    or not 0 < d['depth_m'] < math.inf):
                raise ValueError('Missing localized candidate')
            tracks = frame['tracks']
            track, = [t for t in tracks['tracks'] if t['bbox'] == d['bbox']
                      and t['last_seen'] == data['stamp'] and t['label'] == d['label']]
            entry = seen.setdefault(track['track_id'], dict(first_seq=seq, boxes=0, verified=0))
            entry['boxes'] += 1
            people = frame['people']
            if abs(people['stamp'] - data['stamp']) > .001 or tracks['stamp'] != data['stamp']:
                raise ValueError('Unpaired perception timestamps')
            for person in people['people']:
                if person['track_id'] != track['track_id']:
                    continue
                if (person['hits'] < 3 or not .5 <= person['verify_confidence'] <= 1
                        or person['bbox'] != d['bbox']):
                    raise ValueError('Missing confirmation evidence')
                entry['verified'] += 1
                entry.setdefault('first_verified_seq', seq)
    return dict(bottom_tracks=seen, published_people=reports)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--historical', action='store_true',
                        help='Sampled 1280x720 single-prompt mannequin health logs only')
    parser.add_argument('logs', nargs='+', type=Path)
    args = parser.parse_args()
    for path in args.logs:
        with path.open(encoding='utf-8') as f:
            messages = (json.loads(line) for line in f if line.startswith('{'))
            result = (historical if args.historical else audit)(messages)
        print(json.dumps(dict(directory=path.parent.name, **result), allow_nan=False))


if __name__ == '__main__':
    main()
