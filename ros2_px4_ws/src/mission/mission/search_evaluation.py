"""按实际 search_plan 评估确认事件。只读任务日志，不参与导航或控制。"""

import math

from .polygon import point_in_polygon, polygon_is_simple, signed_area


def _xy(point):
    if not isinstance(point, (list, tuple)) or len(point) < 2:
        return None
    if not all(type(v) in (int, float) and math.isfinite(v) for v in point[:2]):
        return None
    return tuple(point[:2])


def _ring(vertices):
    if not isinstance(vertices, (list, tuple)):
        return None
    points = [_xy(v) for v in vertices]
    if points and points[0] == points[-1]:
        points.pop()
    if (None in points or len(points) < 3 or len(set(points)) != len(points)
            or abs(signed_area(points)) <= 1e-6 or not polygon_is_simple(points)):
        return None
    return points


def _distance_to_edge(point, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    x, y = point[0] - a[0], point[1] - a[1]
    t = max(0.0, min(1.0, (x * dx + y * dy) / (dx * dx + dy * dy)))
    return math.hypot(x - t * dx, y - t * dy)


def outside_distance(point, polygon):
    """水平距离，区域内部及边界均为 0。"""
    if not point or not polygon:
        return None
    if point_in_polygon(*point, polygon):
        return 0.0
    distance = min(_distance_to_edge(point, polygon[i - 1], b)
                   for i, b in enumerate(polygon))
    return 0.0 if distance < 1e-9 else distance


def _finding_metadata(events):
    revisits, discarded = set(), set()
    for event in events:
        if event.get('event') == 'finding':
            items = [event]
        elif event.get('event') == 'done':
            items = event.get('findings') or []
        else:
            continue
        for item in items:
            if item.get('revisit_of'):
                revisits.add(item.get('finding_id'))
            if item.get('discarded'):
                discarded.add(item.get('finding_id'))
    return revisits, discarded


def evaluate_searches(events):
    """以任务内首次确认时间及当时的目标坐标计数，禁止用最终均值回填。"""
    revisits, discarded = _finding_metadata(events)
    seen = set()
    results = []
    current = None
    for event in events:
        name = event.get('event')
        if name == 'search_plan':
            polygon = _ring(event.get('polygon'))
            current = dict(step=event.get('step'), polygon=polygon,
                           inside=0, outside=0, unknown=0, discarded=0,
                           new_inside=0, confirmations=[])
            results.append(current)
            continue
        if name != 'target_confirmed':
            continue
        fid = event.get('finding_id')
        known_id = type(fid) is int and fid > 0
        previous = event.get('tracked_before_search')
        if type(previous) is not bool:
            previous = None
        unknown_history = event.get('track_id') is not None and previous is None
        first = (known_id and fid not in seen and fid not in revisits
                 and not previous and not unknown_history)
        if known_id:
            seen.add(fid)
        # 起飞、扫描等阶段只参与去重，不能给前一个或后一个区域增加发现。
        if (current is None or event.get('step_type') != 'search'
                or event.get('step') is None or event['step'] != current['step']):
            continue
        if known_id and fid in discarded:
            current['discarded'] += 1
            continue
        point = _xy(event.get('world_enu'))
        distance = outside_distance(point, polygon)
        location = 'unknown' if distance is None else ('outside' if distance else 'inside')
        current[location] += 1
        if first and location == 'inside':
            current['new_inside'] += 1
        current['confirmations'].append(dict(
            finding_id=fid, t=event.get('t'), east_north_m=point, location=location,
            outside_m=distance, first_confirmation=first if known_id and not unknown_history else None,
            track_id=event.get('track_id'), tracked_before_search=previous))
    return results


def compare_reference(regions, step, finding_id, east, north):
    """离线人工配对。取指定搜索步骤和 ID 的第一条确认，不挑最近的点。"""
    reference = _xy((east, north))
    if reference is None:
        raise ValueError('参考点必须是有限的地图 ENU 坐标')
    plans = [r for r in regions if r['step'] == step]
    if len(plans) != 1 or not plans[0]['polygon']:
        raise ValueError('找不到唯一且有效的搜索区域')
    region = plans[0]
    match = next((c for c in region['confirmations'] if c['finding_id'] == finding_id), None)
    if finding_id <= 0 or not match or not match['east_north_m']:
        raise ValueError('指定步骤和 ID 缺少有效的首次确认坐标')
    return dict(step=step, finding_id=finding_id, t=match['t'], reference_enu_m=reference,
                reference_inside=outside_distance(reference, region['polygon']) == 0,
                estimate_inside=match['location'] == 'inside',
                error_xy_m=math.dist(reference, match['east_north_m']))
