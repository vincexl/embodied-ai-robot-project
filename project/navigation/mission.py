"""mission.json (REQUIREMENTS.md section 6.3) reader for the navigation package.

Claude-written (2026-11-20). Gives the planner the lines, obstacles and bounds,
and gives the localizer the map segments it matches scans against (obstacle and
landmark outlines; the paper's outline is not a wall and is not matched).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .geometry import Point, Pose, polygon_edges

PROJECT_DIR = Path(__file__).resolve().parents[1]
REPO_DIR = PROJECT_DIR.parent
FIXTURE = Path(__file__).resolve().parent / "tests" / "fixtures" / "stub_mission.json"


@dataclass
class Line:
    id: str
    points: list[Point]

    @property
    def length(self) -> float:
        return sum(math.dist(a, b) for a, b in zip(self.points, self.points[1:]))


@dataclass
class Obstacle:
    id: str
    polygon: list[Point]
    layer: str = "EQUIPMENT"
    height_m: float = 0.3
    mapped: bool = True        # False: inserted object (planner avoids it, localizer ignores it)


@dataclass
class Mission:
    plan: str
    sha256: str
    bounds: tuple[Point, Point]
    dock: Pose
    lines: list[Line]
    obstacles: list[Obstacle]
    landmarks: list[Obstacle] = field(default_factory=list)
    raw: dict[str, Any] = field(default_factory=dict)

    def line(self, line_id: str) -> Line | None:
        return next((ln for ln in self.lines if ln.id == line_id), None)

    def in_bounds(self, p: Point, margin: float = 0.0) -> bool:
        (x0, y0), (x1, y1) = self.bounds
        return x0 - margin <= p[0] <= x1 + margin and y0 - margin <= p[1] <= y1 + margin

    def map_segments(self) -> list[tuple[Point, Point]]:
        """Segments the lidar can see: mapped obstacles (walls, equipment) and landmarks."""
        segs: list[tuple[Point, Point]] = []
        for ob in self.obstacles + self.landmarks:
            if ob.mapped:
                segs.extend(polygon_edges(ob.polygon))
        return segs


def _poly(raw: list) -> list[Point]:
    return [(float(p[0]), float(p[1])) for p in raw]


def load_mission(path: str | Path) -> Mission:
    """Read mission.json with W1's reader (floorplan.mission, the contract owner) and
    convert it to the navigation package's types.

    A 2-point obstacle "polygon" is a wall segment (its edges() is that one segment).
    COLUMNS appear both as obstacles and as landmarks: a landmark with the same
    outline as an obstacle is kept once."""
    import sys
    if str(PROJECT_DIR) not in sys.path:
        sys.path.insert(0, str(PROJECT_DIR))
    from floorplan.mission import load_mission as fp_load   # noqa: E402
    fm = fp_load(path)
    obstacles = [Obstacle(o.id, [tuple(p) for p in o.polygon], o.layer, o.height_m)
                 for o in fm.obstacles]
    seen = {tuple(o.polygon) for o in fm.obstacles}
    landmarks = [Obstacle(lm.id, [tuple(p) for p in lm.polygon], "COLUMNS")
                 for lm in fm.landmarks if tuple(lm.polygon) not in seen]
    return Mission(plan=fm.plan, sha256=fm.sha256, bounds=fm.bounds,
                   dock=(fm.dock.x, fm.dock.y, fm.dock.heading_rad),
                   lines=[Line(ln.id, [tuple(p) for p in ln.points]) for ln in fm.lines],
                   obstacles=obstacles, landmarks=landmarks,
                   raw=json.loads(Path(path).read_text(encoding="utf-8")))


def extra_obstacles(items: list[dict] | None) -> list[Obstacle]:
    """Inserted or detected objects -> Obstacles (not mapped).

    Accepts {"id", "polygon": [[x, y], ...]} or the /objects/unexpected format
    {"id", "x", "y", "size_m"} (a square of side size_m centred on x, y)."""
    out: list[Obstacle] = []
    for i, it in enumerate(items or []):
        oid = str(it.get("id", f"X{i + 1}"))
        if "polygon" in it:
            poly = _poly(it["polygon"])
        else:
            h = float(it.get("size_m", 0.2)) / 2.0
            x, y = float(it["x"]), float(it["y"])
            poly = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h)]
        out.append(Obstacle(oid, poly, "INSERTED", float(it.get("height_m", 0.3)), mapped=False))
    return out


def default_mission_path() -> Path:
    """maps/paper_test/mission.json if W1 has produced it, else the test fixture."""
    real = REPO_DIR / "maps" / "paper_test" / "mission.json"
    return real if real.exists() else FIXTURE
