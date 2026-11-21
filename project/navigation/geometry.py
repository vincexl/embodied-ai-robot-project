"""2D geometry helpers for the navigation package: poses, segments, polygons.

Claude-written (2026-11-20). Plain numpy and math, no ROS. A pose is a tuple
(x, y, theta): metres in the map (= drawing) frame, theta in radians,
counter-clockwise from +x.
"""
from __future__ import annotations

import math
from typing import Iterable, Sequence

import numpy as np

Pose = tuple[float, float, float]
Point = tuple[float, float]


def wrap(angle: float) -> float:
    """Wrap an angle in radians into (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a: Pose, b: Pose) -> Pose:
    """a (+) b: pose b, given in a's frame, expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a: Pose) -> Pose:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def relative(a: Pose, b: Pose) -> Pose:
    """b expressed in a's frame (a^-1 (+) b)."""
    return compose(inverse(a), b)


def body_point(pose: Pose, px: float, py: float) -> Point:
    """A point fixed on the robot (px forward, py left of base_link) in the map frame."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * px - s * py, pose[1] + s * px + c * py)


def point_segment_distance(p: Point, a: Point, b: Point) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def _orient(a: Point, b: Point, c: Point) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(a: Point, b: Point, c: Point, d: Point) -> bool:
    """True if segment ab properly crosses or touches segment cd."""
    d1, d2 = _orient(c, d, a), _orient(c, d, b)
    d3, d4 = _orient(a, b, c), _orient(a, b, d)
    if d1 * d2 < 0 and d3 * d4 < 0:
        return True
    eps = 1e-12
    for p, q, r, o in ((c, d, a, d1), (c, d, b, d2), (a, b, c, d3), (a, b, d, d4)):
        if abs(o) < eps and min(p[0], q[0]) - eps <= r[0] <= max(p[0], q[0]) + eps \
                and min(p[1], q[1]) - eps <= r[1] <= max(p[1], q[1]) + eps:
            return True
    return False


def segment_segment_distance(a: Point, b: Point, c: Point, d: Point) -> float:
    if segments_intersect(a, b, c, d):
        return 0.0
    return min(point_segment_distance(a, c, d), point_segment_distance(b, c, d),
               point_segment_distance(c, a, b), point_segment_distance(d, a, b))


def point_in_polygon(p: Point, poly: Sequence[Point]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > p[1]) != (y2 > p[1]):
            if p[0] < (x2 - x1) * (p[1] - y1) / (y2 - y1) + x1:
                inside = not inside
    return inside


def polygon_edges(poly: Sequence[Point]) -> list[tuple[Point, Point]]:
    """Closed polygon -> its edges. A polygon whose last point repeats the first is fine."""
    pts = [tuple(p) for p in poly]
    if len(pts) > 2 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if len(pts) == 2:                 # a wall segment, not a closed polygon
        return [(pts[0], pts[1])]
    return [(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]


def segment_polygon_distance(a: Point, b: Point, poly: Sequence[Point]) -> float:
    """Distance from segment ab to a filled polygon (0 if they touch or ab is inside)."""
    if point_in_polygon(a, poly) or point_in_polygon(b, poly):
        return 0.0
    return min(segment_segment_distance(a, b, e0, e1) for e0, e1 in polygon_edges(poly))


def polygon_area_centroid(poly: Sequence[Point]) -> tuple[float, Point]:
    pts = [tuple(p) for p in poly]
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    a = cx = cy = 0.0
    for i in range(len(pts)):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % len(pts)]
        cr = x1 * y2 - x2 * y1
        a += cr
        cx += (x1 + x2) * cr
        cy += (y1 + y2) * cr
    a *= 0.5
    if abs(a) < 1e-12:
        xs, ys = zip(*pts)
        return 0.0, (sum(xs) / len(xs), sum(ys) / len(ys))
    return abs(a), (cx / (6 * a), cy / (6 * a))


def transform_polygon(pose: Pose, poly: Iterable[Point]) -> list[Point]:
    return [body_point(pose, px, py) for px, py in poly]


def segments_array(segments: Sequence[tuple[Point, Point]]) -> np.ndarray:
    """List of ((x0, y0), (x1, y1)) -> array shape (M, 4)."""
    if not segments:
        return np.zeros((0, 4))
    return np.array([[a[0], a[1], b[0], b[1]] for a, b in segments], dtype=float)
