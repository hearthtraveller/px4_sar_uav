"""搜索区域评估用合成事件，避免依赖本地飞行日志或仿真。"""

import json
import math

import pytest

from mission.report import summarize
from mission.search_evaluation import compare_reference, evaluate_searches


def plan(step=1, polygon=((-12, 4), (-4, 4), (-4, 12), (-12, 12))):
    return dict(event='search_plan', step=step, polygon=polygon)


def confirm(fid, position, phase='search', step=1):
    return dict(event='target_confirmed', finding_id=fid, world_enu=position,
                step_type=phase, step=step, position_enu=[-8, 8, 2])


def test_first_confirmation_and_revisit_are_task_wide():
    events = [
        confirm(1, [-8, 8], 'takeoff', 0), plan(),
        confirm(1, [-8, 8]), confirm(2, [-7, 7]), confirm(2, [-7, 7]),
        confirm(3, [-9, 9]), confirm(4, [-9, 9], 'scan', 2),
        plan(3), confirm(4, [-9, 9], step=3), confirm(5, [-6, 6], step=3),
        dict(event='done', findings=[dict(finding_id=3, discarded=True),
                                     dict(finding_id=5, revisit_of=2)]),
    ]
    first, second = evaluate_searches(events)
    assert (first['inside'], first['discarded'], first['new_inside']) == (3, 1, 1)
    assert (second['inside'], second['new_inside']) == (2, 0)


def test_position_is_target_at_confirmation_not_vehicle_or_merged_finding():
    events = [plan(), confirm(1, [-15, 16, 1]), confirm(1, [-8, 8, 2]),
              dict(event='finding', finding_id=1, world_enu=[-8, 8])]
    region, = evaluate_searches(events)
    assert region['outside'] == region['inside'] == 1
    assert region['new_inside'] == 0
    assert region['confirmations'][0]['outside_m'] == 5.0


def test_concave_polygon_closed_ring_with_edges_and_vertex():
    region, = evaluate_searches([
        plan(polygon=[[0, 0], [4, 0], [4, 1], [1, 1], [1, 4], [0, 4], [0, 0]]),
        confirm(1, [2, 2]), confirm(2, [4, 1]), confirm(3, [1, 3]), confirm(4, [0.5, 3]),
    ])
    assert (region['outside'], region['new_inside']) == (1, 3)
    assert region['confirmations'][0]['outside_m'] == 1.0


def test_rotated_area_step_binding_and_unknown_identity():
    region, = evaluate_searches([
        plan(polygon=[[0, 1], [1, 0], [0, -1], [-1, 0]]),
        confirm(1, [0, 0], step=2), confirm(2, [0.8, 0.8]),
        confirm(None, [0, 0]), confirm(3, [math.nan, 0]), confirm(4, None),
    ])
    assert (region['inside'], region['outside'], region['unknown']) == (1, 1, 2)
    assert region['new_inside'] == 0
    assert region['confirmations'][0]['outside_m'] == pytest.approx(0.6/math.sqrt(2))


@pytest.mark.parametrize('polygon', [
    None, [], [[1, 1], [2, 2], [3, 3]], [[0, 0], [4, 4], [0, 3], [4, 0]],
    [[1, 1], [2, 0], [None, 2]], [[0, 0], [2, 0], [2, 0], [0, 2]],
])
def test_invalid_region_is_unknown(polygon):
    region, = evaluate_searches([plan(polygon=polygon), confirm(1, [2, 2])])
    assert region['polygon'] is None
    assert region['unknown'] == 1


def test_offline_reference_uses_first_confirmation_and_explicit_id():
    regions = evaluate_searches([plan(), confirm(1, [-15, 16]), confirm(1, [-12, 12])])
    result = compare_reference(regions, 1, 1, -12, 12)
    assert result['error_xy_m'] == 5
    assert result['reference_inside'] and not result['estimate_inside']
    with pytest.raises(ValueError):
        compare_reference(regions, 1, 2, -12, 12)
    with pytest.raises(ValueError):
        compare_reference(regions, 1, 1, math.inf, 0)
    with pytest.raises(ValueError):
        compare_reference(regions * 2, 1, 1, 0, 0)


def test_report_keeps_coverage_distinct_from_discovery(tmp_path):
    path = tmp_path / 'report.jsonl'
    events = [plan(), confirm(1, [-15, 16]), confirm(2, [-8, 7], 'hover', 2),
              dict(event='search_coverage', step=1, observed_cells=256,
                   total_cells=256, coverage_ratio=1.0), dict(event='done')]
    content = '\n'.join(json.dumps(event) for event in events)
    path.write_text(content, encoding='utf-8')
    summarize(str(path))
    text = path.with_suffix('.md').read_text(encoding='utf-8')
    assert '256/256 格（100.0%）' in text
    assert '| 1 | 0 | 1 | 0 | 0 | 0 |' in text
    assert '区外，距边界 5.00 m' in text
    assert path.read_text(encoding='utf-8') == content


@pytest.mark.parametrize('previous,expected', [(True, 0), (False, 1), (None, 0), ('false', 0)])
def test_tracked_people_require_known_start(previous, expected):
    event = dict(confirm(1, [-8, 8]), track_id=33)
    if previous is not None:
        event['tracked_before_search'] = previous
    region, = evaluate_searches([plan(), event])
    assert region['inside'] == 1
    assert region['new_inside'] == expected
    if type(previous) is not bool:
        assert region['confirmations'][0]['first_confirmation'] is None
        assert region['confirmations'][0]['tracked_before_search'] is None
