#!/usr/bin/env python3
"""只读评估带前视图像时间标注的 UE4 遮挡和空区对照飞行。"""

import argparse
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_px4_ws/src/mission'))

from mission.findings import FindingsBook  # noqa: E402
from mission.occlusion_evaluation import evaluate_trial  # noqa: E402
from mission.people import PeopleSurvey, record_age_limit  # noqa: E402
from mission.search_evaluation import outside_distance  # noqa: E402


def replay_outside(events, messages, start, reference, east_limit):
    """Replay verified frames with the east boundary moved west of the reference."""
    plan, = [e for e in events if e['event'] == 'search_plan']
    summary, = [e for e in events if e['event'] == 'people_summary']
    end = start + summary['t'] - plan['t']
    xs, ys = zip(*plan['polygon'])
    if not min(xs) < east_limit < max(xs) or east_limit >= reference[0]:
        raise ValueError('东边界必须在原区间内且位于参考点西侧')
    polygon = [(min(xs), min(ys)), (east_limit, min(ys)),
               (east_limit, max(ys)), (min(xs), max(ys))]
    book = FindingsBook(merge_radius_m=1, merge_revisits=True)
    survey = PeopleSurvey(polygon, 'mannequin', start, book,
                          static_mannequin=plan.get('static_mannequin', False))
    excluded = 0
    for msg in messages:
        now = msg['wall']
        if start <= now < end:
            observations = survey.consume(msg['data'], now, record_age_limit(plan), now - start)
            excluded += sum(finding is None for _, _, finding in observations)
    return dict(east_limit_m=east_limit, reference_outside_m=outside_distance(reference, polygon),
                accepted_frames=survey.frames, outside_tracks=excluded, saved=len(book))


def check_layout(runs, layout):
    """Match neutral scene IDs against the held-out UE readback after all runs."""
    levels = [run['level'] for run in runs]
    if len(set(levels)) != len(levels) or set(levels) != set(layout):
        raise ValueError('盲测地图缺失或重复')
    for run in runs:
        level = run['level']
        if not re.fullmatch(r'SAR_Blind_[ABCD][12]', level) or level != 'SAR_Blind_' + run['directory']:
            raise ValueError('盲测轮次与地图编号不一致')
        point = layout[level]['target']
        if run['target'] != (point is not None) or run.get('reference') != point:
            raise ValueError('盲测标注与 UE4 回读不一致')


def evaluate_run(root, run, reports):
    folder = root / run['directory']
    mission = (folder / 'mission.log').read_text(encoding='utf-8')
    level = run.get('level', 'SAR_WallTarget' if run['target'] else 'SAR_WallEmpty')
    if f'LoadMap: /Game/SAR/{level}?' not in (folder / 'ue.log').read_text(errors='replace'):
        raise ValueError('地图和标注不一致')
    report, = re.findall(r'report_path:=.*?/(report_[0-9-]+\.jsonl)', mission)
    events = [json.loads(line) for line in (reports / report).read_text().splitlines()]
    start, = re.findall(r'\[([\d.]+)\] \[task_executor\]: 执行 step \d+/\d+：search', mission)
    start = float(start)
    messages = []
    for line in (folder / 'perception.log').read_text().splitlines():
        if line.startswith('{'):
            msg = json.loads(line)
            if msg['topic'] == 'people':
                messages.append(msg)
    files = sorted((folder / 'frames').glob('*.jpg'))
    stamps = [float(f.stem) for f in files]
    visible = run.get('visible_frame')
    if visible and not (folder / 'frames' / visible).is_file():
        raise ValueError('缺少标注帧')
    visible_stamp = float(Path(visible).stem) if visible else None
    reference = run.get('reference')
    if bool(reference) != run['target']:
        raise ValueError('参考坐标和地图不一致')
    result = evaluate_trial(events, [m['data'] for m in messages], start, reference, visible_stamp)
    result.update(directory=folder.name, report=report, search_stamp=start,
                  center_look=any(e['event'] == 'center_look_complete' for e in events),
                  visible_frame=visible)
    if result['completed']:
        if not re.search(r'armed=False .*failsafe=False', (folder / 'after.log').read_text()):
            raise ValueError('未核实上锁')
        if not stamps or min(stamps) > start - 5:
            raise ValueError('起飞前画面缺失')
        if result.get('source_stamp') and not any(
                abs(t - result['source_stamp']) < 1e-6 for t in stamps):
            raise ValueError('缺少确认源帧')
        if reference is not None and 'east_limit' in run:
            result['boundary_replay'] = replay_outside(
                events, messages, start, reference, run['east_limit'])
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('annotations', type=Path)
    parser.add_argument('root', type=Path, help='每轮含 mission.log、perception.log、ue.log 和 frames/')
    parser.add_argument('--reports', default=Path('logs/tasks'), type=Path)
    parser.add_argument('--layout', type=Path, help='盲测完成后导出的 UE4 地图回读清单')
    args = parser.parse_args()
    try:
        runs = json.loads(args.annotations.read_text())
        if args.layout:
            check_layout(runs, json.loads(args.layout.read_text()))
        elif any('level' in run for run in runs):
            parser.error('指定盲测地图时需要 --layout')
    except (KeyError, OSError, ValueError) as exc:
        parser.error(str(exc))
    seen = set()
    for run in runs:
        try:
            result = evaluate_run(args.root, run, args.reports)
            if result['report'] in seen:
                raise ValueError('重复报告')
            seen.add(result['report'])
            print(json.dumps(result, allow_nan=False))
        except (ValueError, KeyError, OSError) as exc:
            parser.error(f"{run['directory']}: {exc}")


if __name__ == '__main__':
    main()
