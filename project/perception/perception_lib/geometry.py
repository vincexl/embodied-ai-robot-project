"""2D geometry helpers for the perception nodes: poses, segments, polygons.

Claude-written (2026-11-20). Everything is in meters and radians, in the map
(drawing) frame unless a name says otherwise. Points are numpy arrays of shape
(N, 2); segments are arrays of shape (M, 4) holding x1, y1, x2, y2.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class Pose2D:
    """Robot base_link pose in the map frame."""

    x: float
    y: float
    yaw: float

    def to_map(self, pts_robot: np.ndarray) -> np.ndarray:
        """Transform (N, 2) points from the robot frame to the map frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        pts = np.asarray(pts_robot, dtype=float).reshape(-1, 2)
        return np.column_stack((self.x + c * pts[:, 0] - s * pts[:, 1],
                                self.y + s * pts[:, 0] + c * pts[:, 1]))

    def to_robot(self, pts_map: np.ndarray) -> np.ndarray:
        """Transform (N, 2) points from the map frame to the robot frame."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        pts = np.asarray(pts_map, dtype=float).reshape(-1, 2)
        dx, dy = pts[:, 0] - self.x, pts[:, 1] - self.y
        return np.column_stack((c * dx + s * dy, -s * dx + c * dy))


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Heading (rad) from a quaternion, ignoring roll and pitch."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def wrap_line_angle(a: float) -> float:
    """Wrap the angle between two undirected lines to (-pi/2, pi/2]."""
    a = wrap_angle(a)
    if a > math.pi / 2:
        a -= math.pi
    elif a <= -math.pi / 2:
        a += math.pi
    return a


def polygon_edges(polygon: list) -> np.ndarray:
    """Closed polygon [[x, y], ...] -> (M, 4) edge segments."""
    pts = np.asarray(polygon, dtype=float).reshape(-1, 2)
    if len(pts) < 2:
        return np.zeros((0, 4))
    if np.allclose(pts[0], pts[-1]):
        pts = pts[:-1]
    nxt = np.roll(pts, -1, axis=0)
    if len(pts) == 2:          # a 2-point "polygon" is one wall segment
        nxt = nxt[:1]
        pts = pts[:1]
    return np.hstack((pts, nxt))


def point_segment_distances(pts: np.ndarray, segs: np.ndarray) -> np.ndarray:
    """Distance from each point to its nearest segment: (N,) array.

    Returns +inf for every point when there are no segments.
    """
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    if len(segs) == 0 or len(pts) == 0:
        return np.full(len(pts), np.inf)
    a = segs[:, 0:2][None, :, :]           # (1, M, 2)
    b = segs[:, 2:4][None, :, :]
    p = pts[:, None, :]                    # (N, 1, 2)
    ab = b - a
    len2 = np.maximum((ab ** 2).sum(axis=2), 1e-12)
    t = np.clip(((p - a) * ab).sum(axis=2) / len2, 0.0, 1.0)
    closest = a + t[:, :, None] * ab
    d = np.sqrt(((p - closest) ** 2).sum(axis=2))
    return d.min(axis=1)


def points_in_polygon(pts: np.ndarray, polygon: list) -> np.ndarray:
    """Even-odd rule point-in-polygon test: (N,) bool array."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    poly = np.asarray(polygon, dtype=float).reshape(-1, 2)
    inside = np.zeros(len(pts), dtype=bool)
    if len(poly) < 3:
        return inside
    x, y = pts[:, 0], pts[:, 1]
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        crosses = (yi > y) != (yj > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            x_cross = (xj - xi) * (y - yi) / (yj - yi) + xi
        inside ^= crosses & (x < x_cross)
        j = i
    return inside


def distance_to_rectangle(pts_robot: np.ndarray, x_min: float, x_max: float,
                          y_min: float, y_max: float) -> np.ndarray:
    """Distance from robot-frame points to an axis-aligned rectangle (0 inside)."""
    pts = np.asarray(pts_robot, dtype=float).reshape(-1, 2)
    dx = np.maximum(np.maximum(x_min - pts[:, 0], 0.0), pts[:, 0] - x_max)
    dy = np.maximum(np.maximum(y_min - pts[:, 1], 0.0), pts[:, 1] - y_max)
    return np.hypot(dx, dy)


@dataclass
class Mission:
    """The parts of mission.json (REQUIREMENTS section 6.3) that W4 uses."""

    plan: str
    bounds: tuple[float, float, float, float] | None   # xmin, ymin, xmax, ymax
    map_segments: np.ndarray                             # (M, 4) walls, boxes, landmarks
    polygons: list = field(default_factory=list)         # solid shapes, for "inside" tests
    lines: list = field(default_factory=list)            # [{"id", "points"}]

    def in_bounds(self, pts: np.ndarray, margin: float = 0.0) -> np.ndarray:
        """True for points inside the drawing bounds shrunk by margin."""
        pts = np.asarray(pts, dtype=float).reshape(-1, 2)
        if self.bounds is None:
            return np.ones(len(pts), dtype=bool)
        xmin, ymin, xmax, ymax = self.bounds
        return ((pts[:, 0] >= xmin + margin) & (pts[:, 0] <= xmax - margin)
                & (pts[:, 1] >= ymin + margin) & (pts[:, 1] <= ymax - margin))

    def line_segments(self) -> list[tuple[str, np.ndarray, np.ndarray]]:
        """Every straight piece of every line to mark: (line id, start, end)."""
        out = []
        for line in self.lines:
            pts = np.asarray(line.get("points", []), dtype=float).reshape(-1, 2)
            for k in range(len(pts) - 1):
                out.append((str(line.get("id", "?")), pts[k], pts[k + 1]))
        return out


def load_mission(path: str | Path) -> Mission:
    """Read mission.json, or a job folder that contains one."""
    p = Path(path)
    if p.is_dir():
        p = p / "mission.json"
    data = json.loads(p.read_text(encoding="utf-8"))
    return mission_from_dict(data)


def mission_from_dict(data: dict) -> Mission:
    """Build a Mission from the mission.json dictionary."""
    segs, polys = [], []
    for item in list(data.get("obstacles", [])) + list(data.get("landmarks", [])):
        poly = item.get("polygon") or []
        if len(poly) >= 2:
            segs.append(polygon_edges(poly))
        if len(poly) >= 3:
            polys.append(poly)
    bounds = None
    if data.get("bounds"):
        (xmin, ymin), (xmax, ymax) = data["bounds"]
        bounds = (float(xmin), float(ymin), float(xmax), float(ymax))
    return Mission(plan=str(data.get("plan", "")), bounds=bounds,
                   map_segments=np.vstack(segs) if segs else np.zeros((0, 4)),
                   polygons=polys, lines=list(data.get("lines", [])))


def polyline_distance_ahead(pts: np.ndarray, path: np.ndarray, start_xy: np.ndarray,
                            length: float) -> np.ndarray:
    """Distance from points to the part of a path that lies ahead of start_xy.

    The path is an (K, 2) polyline in the map frame. The part used starts at
    the projection of start_xy onto the path and runs `length` meters along it.
    """
    path = np.asarray(path, dtype=float).reshape(-1, 2)
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    if len(path) < 2:
        return np.full(len(pts), np.inf)
    segs = np.hstack((path[:-1], path[1:]))
    # Find the segment and parameter closest to the robot.
    best = (np.inf, 0, 0.0)
    for k, (x1, y1, x2, y2) in enumerate(segs):
        ab = np.array([x2 - x1, y2 - y1])
        t = float(np.clip(np.dot(start_xy - [x1, y1], ab) / max(ab @ ab, 1e-12), 0, 1))
        d = float(np.hypot(*(np.array([x1, y1]) + t * ab - start_xy)))
        if d < best[0]:
            best = (d, k, t)
    _, k0, t0 = best
    # Walk forward from there, cutting the path at `length`.
    pieces, left = [], length
    x1, y1, x2, y2 = segs[k0]
    a = np.array([x1, y1]) + t0 * np.array([x2 - x1, y2 - y1])
    for k in range(k0, len(segs)):
        b = segs[k, 2:4]
        if k > k0:
            a = segs[k, 0:2]
        seg_len = float(np.hypot(*(b - a)))
        if seg_len >= left:
            b = a + (b - a) * (left / max(seg_len, 1e-12))
            pieces.append(np.hstack((a, b)))
            break
        pieces.append(np.hstack((a, b)))
        left -= seg_len
    return point_segment_distances(pts, np.vstack(pieces))
