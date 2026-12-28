"""任务约束与搜索报告共用的平面多边形运算。"""


def signed_area(points):
    area = 0.0
    for i, (x1, y1) in enumerate(points):
        x2, y2 = points[(i + 1) % len(points)]
        area += x1 * y2 - x2 * y1
    return area / 2.0


def _segments_intersect(a, b, c, d):
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    def on_segment(p, q, r):
        return (min(p[0], r[0]) <= q[0] <= max(p[0], r[0])
                and min(p[1], r[1]) <= q[1] <= max(p[1], r[1])
                and abs(cross(p, q, r)) < 1e-9)

    o1, o2, o3, o4 = cross(a, b, c), cross(a, b, d), cross(c, d, a), cross(c, d, b)
    if (o1 * o2 < 0) and (o3 * o4 < 0):
        return True
    return (on_segment(a, c, b) or on_segment(a, d, b)
            or on_segment(c, a, d) or on_segment(c, b, d))


def polygon_is_simple(points):
    n = len(points)
    for i in range(n):
        a, b = points[i], points[(i + 1) % n]
        for j in range(i + 1, n):
            if j == i or (j + 1) % n == i or (i + 1) % n == j:
                continue
            c, d = points[j], points[(j + 1) % n]
            if _segments_intersect(a, b, c, d):
                return False
    return True


def point_in_polygon(east, north, polygon):
    inside = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if ((yi > north) != (yj > north)) and (
                east < (xj - xi) * (north - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside
