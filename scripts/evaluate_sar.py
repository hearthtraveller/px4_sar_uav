#!/usr/bin/env python3
"""只读回放一个或多个任务 JSONL，每份报告输出一行 JSON。"""

import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src/mission'))

from mission.search_evaluation import compare_reference, evaluate_searches  # noqa: E402


def evaluate(path, reference=None):
    with path.open(encoding='utf-8') as handle:
        events = [json.loads(line) for line in handle if line.strip()]
    if any(not isinstance(event, dict) for event in events):
        raise ValueError('报告包含非事件记录')
    if sum(e.get('event') == 'task_accepted' for e in events) > 1:
        raise ValueError('一个报告只能包含一次任务')
    regions = evaluate_searches(events)
    if not regions:
        raise ValueError('没有 search_plan')
    coverage = {e['step']: e for e in events
                if e.get('event') == 'search_coverage' and 'step' in e}
    for region in regions:
        cov = coverage.get(region['step'], {})
        region['coverage_ratio'] = cov.get('coverage_ratio')
    names = {e.get('event') for e in events}
    result = dict(report=str(path), completed='done' in names and 'abort' not in names,
                  regions=regions)
    if reference:
        step, fid, east, north = reference
        result['localization'] = compare_reference(
            regions, int(step), int(fid), float(east), float(north))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reports', nargs='+', type=Path)
    parser.add_argument('--reference', nargs=4, metavar=('STEP', 'ID', 'EAST', 'NORTH'),
                        help='单份报告的人工配对参考点，地图 ENU 坐标，单位米')
    args = parser.parse_args()
    if args.reference and len(args.reports) != 1:
        parser.error('参考点只可用于单份报告')
    failed = False
    for path in args.reports:
        try:
            result = evaluate(path, args.reference)
            print(json.dumps(result, ensure_ascii=False, allow_nan=False))
        except (OSError, ValueError) as exc:
            failed = True
            print(f'{path}: {exc}', file=sys.stderr)
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
