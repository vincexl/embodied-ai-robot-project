"""Pen trace bookkeeping (SM-5, SM-8), without ROS or Gazebo so it can be unit-tested.

Claude-written, 2026-11-20. Feed it the true pen-tip position and whether the pen is down;
it keeps one polyline per stroke (pen-down to pen-up) and hands out ink segments to draw
in Gazebo: one flat box per `spawn_every` metres of travel, so a 1 m line is ~20 boxes,
plus the last piece when the pen lifts.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

Point = tuple[float, float]


def pen_tip_world(x: float, y: float, yaw: float, pen_x: float, pen_y: float) -> Point:
    """base_link pose in the world + pen offset in base_link -> pen tip in the world."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * pen_x - s * pen_y, y + s * pen_x + c * pen_y


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


@dataclass
class PenTracer:
    min_step: float = 0.001        # record a new polyline point after this much travel (m)
    spawn_every: float = 0.02      # draw an ink box after this much travel (m)
    stroke: int = 0                # current stroke number (1, 2, ...); 0 = none yet
    drawing: bool = False
    points: list = field(default_factory=list)       # current stroke's polyline
    strokes: list = field(default_factory=list)      # finished strokes: lists of points
    _anchor: Point | None = None   # start of the ink not yet handed out

    def update(self, p: Point, down: bool) -> tuple[list[tuple[int, float, float]], list[tuple[Point, Point]]]:
        """Returns (new polyline points as (stroke, x, y), new ink segments as (a, b))."""
        new_points: list[tuple[int, float, float]] = []
        segments: list[tuple[Point, Point]] = []
        if down and not self.drawing:
            self.drawing, self.stroke = True, self.stroke + 1
            self.points, self._anchor = [p], p
            new_points.append((self.stroke, p[0], p[1]))
        elif down:
            if math.dist(p, self.points[-1]) >= self.min_step:
                self.points.append(p)
                new_points.append((self.stroke, p[0], p[1]))
            if math.dist(p, self._anchor) >= self.spawn_every:
                segments.append((self._anchor, p))
                self._anchor = p
        elif self.drawing:
            segments.extend(self._finish())
        return new_points, segments

    def _finish(self) -> list[tuple[Point, Point]]:
        self.drawing = False
        last = self.points[-1]
        out = []
        if self._anchor is not None:
            # A dot if the pen went down and up without moving: still visible ink.
            out.append((self._anchor, last))
        self.strokes.append(self.points)
        self._anchor = None
        return out

    def all_strokes(self) -> list[list[Point]]:
        return self.strokes + ([self.points] if self.drawing else [])
