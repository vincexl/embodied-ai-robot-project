"""Small 2D geometry helpers used by the validator, the map rasterizer and the world writer.

Claude-written (2026-11-20). Points are (x, y) tuples in meters. No external library:
the drawings are small enough that plain loops are fast and easy to check.
"""
from __future__ import annotations

import math

Point = tuple[float, float]
Segment = tuple[Point, Point]

EPS = 1e-9


def cross(o: Point, a: Point, b: Point) -> float:
    """z of (a - o) x (b - o): > 0 if o -> a -> b turns left."""
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def path_length(points: list[Point]) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def segments_of(points: list[Point], closed: bool) -> list[Segment]:
    """Consecutive point pairs; a closed ring also gets its closing edge."""
    segs = list(zip(points, points[1:]))
    if closed and len(points) > 2 and points[0] != points[-1]:
        segs.append((points[-1], points[0]))
    return segs


def point_segment_distance(p: Point, s: Segment) -> float:
    (ax, ay), (bx, by) = s
    dx, dy = bx - ax, by - ay
    den = dx * dx + dy * dy
    if den < EPS:
        return math.dist(p, s[0])
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / den))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def _on_segment(p: Point, s: Segment) -> bool:
    return point_segment_distance(p, s) < 1e-9


def segments_intersect(s1: Segment, s2: Segment) -> bool:
    """True if the two closed segments share at least one point (touching counts)."""
    p1, p2 = s1
    q1, q2 = s2
    d1, d2 = cross(q1, q2, p1), cross(q1, q2, p2)
    d3, d4 = cross(p1, p2, q1), cross(p1, p2, q2)
    if ((d1 > EPS and d2 < -EPS) or (d1 < -EPS and d2 > EPS)) and \
       ((d3 > EPS and d4 < -EPS) or (d3 < -EPS and d4 > EPS)):
        return True
    return any(_on_segment(p, s) for p, s in ((p1, s2), (p2, s2), (q1, s1), (q2, s1)))


def segment_distance(s1: Segment, s2: Segment) -> float:
    if segments_intersect(s1, s2):
        return 0.0
    return min(point_segment_distance(s1[0], s2), point_segment_distance(s1[1], s2),
               point_segment_distance(s2[0], s1), point_segment_distance(s2[1], s1))


def point_in_polygon(p: Point, poly: list[Point]) -> bool:
    """Even-odd rule; points exactly on an edge may go either way."""
    x, y = p
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            if x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


def bbox(points: list[Point]) -> tuple[float, float, float, float]:
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return min(xs), min(ys), max(xs), max(ys)


def as_rectangle(poly: list[Point], tol: float = 1e-4) -> tuple[float, float, float, float, float] | None:
    """If poly is a rectangle, return (cx, cy, length, width, yaw_rad), else None.

    length runs along the first edge, so yaw is that edge's direction.
    """
    pts = list(poly)
    if len(pts) == 5 and math.dist(pts[0], pts[-1]) < tol:
        pts = pts[:4]
    if len(pts) != 4:
        return None
    a, b, c, d = pts
    # a rectangle's diagonals bisect each other and have equal length
    if math.dist(((a[0] + c[0]) / 2, (a[1] + c[1]) / 2), ((b[0] + d[0]) / 2, (b[1] + d[1]) / 2)) > tol:
        return None
    if abs(math.dist(a, c) - math.dist(b, d)) > tol:
        return None
    length, width = math.dist(a, b), math.dist(b, c)
    if length < tol or width < tol:
        return None
    yaw = math.atan2(b[1] - a[1], b[0] - a[0])
    return (a[0] + c[0]) / 2, (a[1] + c[1]) / 2, length, width, yaw


def circle_polygon(cx: float, cy: float, r: float, n: int = 24) -> list[Point]:
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
            for k in range(n)]
