"""mission.json (section 6.3 of REQUIREMENTS.md): dataclasses, loader and writer.

Claude-written (2026-11-20), workstream W1. Other workstreams import this instead of parsing
the JSON by hand:

    from floorplan.mission import load_mission
    m = load_mission("/workspace/maps/paper_test/mission.json")
    for line in m.lines:
        print(line.id, line.start, line.end, line.length_m)
    m.in_bounds(0.5, 0.5)      # SF-7 check against the drawing area

All coordinates are meters in the drawing frame, which is the ROS map frame (FP-7).

Conventions inside the frozen schema:
  - A closed marking polyline lists its first point again at the end.
  - An obstacle polygon with exactly 2 points is a wall segment of zero thickness (open
    polylines on WALLS or EQUIPMENT are split into such segments). Use Obstacle.edges(), which
    handles both cases, rather than closing the ring yourself.
  - Landmarks (COLUMNS) also appear in obstacles, with the same id.
  - bounds is the bounding box of the drawing area (BOUNDARY outline, or the walls).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

Point = tuple[float, float]

REQUIRED_KEYS = ("plan", "sha256", "units", "bounds", "dock", "lines", "obstacles", "landmarks", "warnings")


class MissionError(ValueError):
    """mission.json does not follow section 6.3."""


@dataclass(frozen=True)
class Dock:
    x: float
    y: float
    heading_deg: float

    @property
    def heading_rad(self) -> float:
        return math.radians(self.heading_deg)


@dataclass(frozen=True)
class Line:
    id: str
    points: tuple[Point, ...]
    length_m: float

    @property
    def start(self) -> Point:
        return self.points[0]

    @property
    def end(self) -> Point:
        return self.points[-1]

    @property
    def segments(self) -> list[tuple[Point, Point]]:
        return list(zip(self.points, self.points[1:]))


@dataclass(frozen=True)
class Obstacle:
    id: str
    layer: str
    polygon: tuple[Point, ...]
    height_m: float

    @property
    def is_segment(self) -> bool:
        return len(self.polygon) == 2

    def edges(self) -> list[tuple[Point, Point]]:
        if self.is_segment:
            return [(self.polygon[0], self.polygon[1])]
        p = self.polygon
        return [(p[i], p[(i + 1) % len(p)]) for i in range(len(p))]


@dataclass(frozen=True)
class Landmark:
    id: str
    polygon: tuple[Point, ...]


@dataclass
class Mission:
    plan: str
    sha256: str
    units: str
    bounds: tuple[Point, Point]
    dock: Dock
    lines: list[Line]
    obstacles: list[Obstacle] = field(default_factory=list)
    landmarks: list[Landmark] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    def line(self, line_id: str) -> Line:
        for ln in self.lines:
            if ln.id == line_id:
                return ln
        raise KeyError(f"unknown line id {line_id}; known ids: {[ln.id for ln in self.lines]}")

    def in_bounds(self, x: float, y: float, margin: float = 0.0) -> bool:
        """True if (x, y) is inside the drawing area shrunk by margin meters (SF-7)."""
        (x0, y0), (x1, y1) = self.bounds
        return x0 + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin

    # ----- JSON -----

    def to_dict(self) -> dict:
        r = _round
        return {
            "plan": self.plan, "sha256": self.sha256, "units": self.units,
            "bounds": [[r(v) for v in p] for p in self.bounds],
            "dock": {"x": r(self.dock.x), "y": r(self.dock.y), "heading_deg": r(self.dock.heading_deg)},
            "lines": [{"id": ln.id, "points": [[r(x), r(y)] for x, y in ln.points],
                       "length_m": r(ln.length_m)} for ln in self.lines],
            "obstacles": [{"id": o.id, "layer": o.layer, "polygon": [[r(x), r(y)] for x, y in o.polygon],
                           "height_m": r(o.height_m)} for o in self.obstacles],
            "landmarks": [{"id": lm.id, "polygon": [[r(x), r(y)] for x, y in lm.polygon]}
                          for lm in self.landmarks],
            "warnings": list(self.warnings),
        }

    @classmethod
    def from_dict(cls, d: dict) -> "Mission":
        missing = [k for k in REQUIRED_KEYS if k not in d]
        if missing:
            raise MissionError(f"mission.json is missing {missing}")
        if d["units"] != "m":
            raise MissionError(f"mission.json units must be 'm', got {d['units']!r}")
        try:
            (x0, y0), (x1, y1) = d["bounds"]
            dock = Dock(float(d["dock"]["x"]), float(d["dock"]["y"]), float(d["dock"]["heading_deg"]))
            lines = [Line(str(ln["id"]), _pts(ln["points"]), float(ln["length_m"])) for ln in d["lines"]]
            obstacles = [Obstacle(str(o["id"]), str(o["layer"]), _pts(o["polygon"]), float(o["height_m"]))
                         for o in d["obstacles"]]
            landmarks = [Landmark(str(lm["id"]), _pts(lm["polygon"])) for lm in d["landmarks"]]
        except (KeyError, TypeError, ValueError) as exc:
            raise MissionError(f"mission.json has a malformed entry: {exc!r}") from exc
        if x1 < x0 or y1 < y0:
            raise MissionError("mission.json bounds must be [[xmin, ymin], [xmax, ymax]]")
        if any(len(ln.points) < 2 for ln in lines):
            raise MissionError("every line needs at least 2 points")
        if any(len(o.polygon) < 2 for o in obstacles):
            raise MissionError("every obstacle needs at least 2 points")
        ids = [ln.id for ln in lines]
        if len(ids) != len(set(ids)):
            raise MissionError("line ids must be unique")
        return cls(str(d["plan"]), str(d["sha256"]), "m", ((float(x0), float(y0)), (float(x1), float(y1))),
                   dock, lines, obstacles, landmarks, [str(w) for w in d["warnings"]])


def _round(v: float) -> float:
    return round(float(v), 4)  # 0.1 mm is far below anything the robot can draw


def _pts(seq) -> tuple[Point, ...]:
    out = []
    for p in seq:
        x, y = p
        out.append((float(x), float(y)))
    return tuple(out)


def load_mission(path: str | Path) -> Mission:
    with open(path, encoding="utf-8") as f:
        return Mission.from_dict(json.load(f))


def save_mission(m: Mission, path: str | Path) -> None:
    Path(path).write_text(json.dumps(m.to_dict(), indent=2) + "\n", encoding="utf-8")
