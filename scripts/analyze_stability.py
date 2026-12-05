#!/usr/bin/env python3
"""Summarize stability runs produced by /tmp/run_stability.sh."""
import glob
import json
import os
import re
import sys


def parse_report(path):
    events = []
    for line in open(path, encoding='utf-8'):
        try:
            events.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    out = {'events': events}
    for event in events:
        name = event.get('event')
        if name == 'target_confirmed':
            out.setdefault('confirmed', []).append(event)
        elif name == 'search_acquire_start':
            out['acquire_start'] = event
        elif name == 'search_acquire_done':
            out['acquire_done'] = event
        elif name == 'acquire_target_lost':
            out.setdefault('lost', []).append(event)
        elif name == 'search_failed_return':
            out.setdefault('failed_return', []).append(event)
        elif name == 'abort':
            out.setdefault('abort', []).append(event)
        elif name == 'done':
            out['done'] = event
    return out


def parse_detector(path):
    text = ''
    if os.path.exists(path):
        text = open(path, encoding='utf-8', errors='replace').read()
    return {
        'qwen_ok': len(re.findall(r'Qwen 复核通过', text)),
        'qwen_rejected': len(re.findall(r'Qwen 复核拒绝', text)),
        'pair_drops': len(re.findall(r'同帧深度', text)),
        'confirmed_logs': len(re.findall(r'确认目标 track=', text)),
    }


def parse_perception(path):
    health = []
    best = []
    if not os.path.exists(path):
        return {'health': 0, 'best': 0, 'max_best_gap_s': None,
                'states': {}, 'verify': {}}
    for line in open(path, encoding='utf-8', errors='replace'):
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        if row.get('topic') == 'health':
            health.append(row)
        elif row.get('topic') == 'best':
            best.append(row)
    gaps = [b['wall'] - a['wall'] for a, b in zip(best, best[1:])]
    states = {}
    for row in health:
        state = row.get('data', {}).get('state')
        states[state] = states.get(state, 0) + 1
    verify = health[-1].get('data', {}).get('verify_counts', {}) if health else {}
    return {'health': len(health), 'best': len(best),
            'max_best_gap_s': round(max(gaps), 2) if gaps else None,
            'states': states, 'verify': verify}


def parse_collision(path):
    if not os.path.exists(path):
        return []
    text = open(path, encoding='utf-8', errors='replace').read()
    return sorted(set(re.findall(r'collision object=(\S+)', text)))


def summarize_run(run_dir):
    report_path = os.path.join(run_dir, 'report.jsonl')
    if not os.path.exists(report_path):
        return {'run': os.path.basename(run_dir), 'success': False,
                'reason': 'no report'}
    report = parse_report(report_path)
    detector = parse_detector(os.path.join(run_dir, 'detector.log'))
    perception = parse_perception(os.path.join(run_dir, 'perception.jsonl'))
    collisions = parse_collision(os.path.join(run_dir, 'bringup.log'))
    lost = report.get('lost', [])
    failed = report.get('failed_return', [])
    aborts = report.get('abort', [])
    success = (('acquire_done' in report) and not lost and not failed and not aborts)
    summary = {
        'run': os.path.basename(run_dir),
        'success': success,
        'confirmed': [round(float(e.get('world_enu', [0, 0, 0])[0]), 1)
                      for e in report.get('confirmed', [])],
        'confirmed_y': [round(float(e.get('world_enu', [0, 0, 0])[1]), 1)
                        for e in report.get('confirmed', [])],
        'acquire_start_t': (report.get('acquire_start') or {}).get('t'),
        'acquire_done_t': (report.get('acquire_done') or {}).get('t'),
        'lost_count': len(lost),
        'failed_return': [e.get('reason') for e in failed],
        'aborts': [e.get('reason') for e in aborts],
        'goal': (report.get('acquire_done') or {}).get('goal'),
        'detector': detector,
        'perception': perception,
        'collision_objects': collisions,
    }
    return summary


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else '.'
    runs = sorted(glob.glob(os.path.join(root, 'run*')))
    results = [summarize_run(run) for run in runs]
    print(json.dumps(results, ensure_ascii=False, indent=2))
    if results:
        ok = sum(1 for r in results if r.get('success'))
        print(f'\nSUCCESS {ok}/{len(results)}')
    out = os.path.join(root, 'analysis.json')
    with open(out, 'w', encoding='utf-8') as handle:
        json.dump(results, handle, ensure_ascii=False, indent=2)
    print('saved', out)


if __name__ == '__main__':
    main()
