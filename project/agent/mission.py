"""Load the active job's mission.json (REQUIREMENTS section 6.3) and answer geometry questions.

Claude-written (2026-11-20). W1's web service writes maps/<plan>/mission.json; this
module finds the active one, checks that it has the fields the agent needs, and
gives the tools one place to ask "is this line known?" and "is this point inside
the drawing?" (SF-7). The drawing frame is the map frame (FP-7), so no offsets.

Which job folder is active, first match wins:
    MISSION_JSON           path to a mission.json
    JOB_DIR                folder that holds mission.json (and job_log.jsonl)
    maps/active_plan.json  written by W1's "activate" button: {"name", "mode", "mission", ...}
    fixture                tests/fixtures/paper_test/mission.json

The file is validated with W1's floorplan.mission.load_mission() (the schema's
owner) and then used here as a plain dict.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import sys
from pathlib import Path

AGENT_DIR = Path(__file__).resolve().parent
REPO_ROOT = AGENT_DIR.parents[1]
FIXTURE = AGENT_DIR / "tests" / "fixtures" / "paper_test" / "mission.json"
REQUIRED_KEYS = ("plan", "bounds", "dock", "lines")


class MissionError(ValueError):
    """mission.json is missing or does not follow the contract."""


def active_mission_path() -> Path:
    """Path of the active job's mission.json (see the module docstring for the order)."""
    if os.environ.get("MISSION_JSON"):
        return Path(os.environ["MISSION_JSON"])
    if os.environ.get("JOB_DIR"):
        return Path(os.environ["JOB_DIR"]) / "mission.json"
    active = REPO_ROOT / "maps" / "active_plan.json"
    if active.exists():
        try:
            record = json.loads(active.read_text(encoding="utf-8"))
        except json.JSONDecodeError as exc:
            raise MissionError(f"{active} is not valid JSON: {exc}") from exc
        mission = Path(record.get("mission") or "")
        if record.get("mission") and mission.exists():
            return mission
        # the recorded path may come from another mount; the plan name is enough
        return REPO_ROOT / "maps" / record["name"] / "mission.json"
    return FIXTURE


def _validate_with_floorplan(path: Path) -> dict | None:
    """W1's loader checks the schema; returns its normalised dict, or None if W1's
    package is not importable (then only this module's lighter checks apply)."""
    if str(REPO_ROOT / "project") not in sys.path:
        sys.path.insert(0, str(REPO_ROOT / "project"))
    try:
        from floorplan.mission import MissionError as FloorplanError
        from floorplan.mission import load_mission as fp_load
    except ImportError:
        return None
    try:
        return fp_load(path).to_dict()
    except FloorplanError as exc:
        raise MissionError(str(exc)) from exc


class Mission:
    """The lines, obstacles and drawing bounds of one job, in meters in the map frame."""

    def __init__(self, data: dict, path: Path | None = None, file_sha256: str = ""):
        missing = [k for k in REQUIRED_KEYS if k not in data]
        if missing:
            raise MissionError(f"mission.json is missing {missing}")
        self.data = data
        self.path = path
        self.name: str = data["plan"]
        # W1 puts the drawing's checksum in "sha256"; fall back to the file's own hash
        self.sha256: str = data.get("sha256") or file_sha256
        (self.xmin, self.ymin), (self.xmax, self.ymax) = data["bounds"]
        self.dock: dict = data["dock"]
        self.lines: dict[str, dict] = {}
        for line in data["lines"]:
            if len(line.get("points", [])) < 2:
                raise MissionError(f"line {line.get('id')} has fewer than 2 points")
            line.setdefault("length_m", polyline_length(line["points"]))
            self.lines[line["id"]] = line
        self.obstacles: list[dict] = data.get("obstacles", [])
        self.warnings: list[str] = data.get("warnings", [])

    @property
    def job_dir(self) -> Path | None:
        return self.path.parent if self.path else None

    def line(self, line_id: str) -> dict | None:
        return self.lines.get(line_id.strip().upper()) if line_id else None

    def inside(self, x: float, y: float, margin: float = 0.0) -> bool:
        """True if (x, y) lies inside the drawing bounds shrunk by margin (SF-7)."""
        return (self.xmin + margin <= x <= self.xmax - margin
                and self.ymin + margin <= y <= self.ymax - margin)

    def bounds_text(self) -> str:
        return f"x {self.xmin:g}..{self.xmax:g} m, y {self.ymin:g}..{self.ymax:g} m"


def load_mission(path: Path | str | None = None) -> Mission:
    path = Path(path) if path else active_mission_path()
    if not path.exists():
        raise MissionError(f"no mission.json at {path}")
    raw = path.read_bytes()
    try:
        data = json.loads(raw)
    except json.JSONDecodeError as exc:
        raise MissionError(f"{path} is not valid JSON: {exc}") from exc
    checked = _validate_with_floorplan(path)
    return Mission(checked if checked is not None else data, path, hashlib.sha256(raw).hexdigest())


def polyline_length(points: list[list[float]]) -> float:
    return round(sum(math.dist(a, b) for a, b in zip(points, points[1:])), 3)


def point_segment_distance(p, a, b) -> float:
    """Shortest distance from point p to segment ab."""
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    if length_sq == 0:
        return math.dist(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / length_sq))
    return math.dist(p, (ax + t * dx, ay + t * dy))


def _segments_cross(a, b, c, d) -> bool:
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    d1, d2 = orient(c, d, a), orient(c, d, b)
    d3, d4 = orient(a, b, c), orient(a, b, d)
    return (d1 * d2 < 0) and (d3 * d4 < 0)


def point_in_polygon(p, polygon) -> bool:
    inside = False
    n = len(polygon)
    for i in range(n):
        (x1, y1), (x2, y2) = polygon[i], polygon[(i + 1) % n]
        if (y1 > p[1]) != (y2 > p[1]):
            x_cross = x1 + (p[1] - y1) * (x2 - x1) / (y2 - y1)
            if p[0] < x_cross:
                inside = not inside
    return inside


def segment_polygon_distance(a, b, polygon) -> float:
    """0 if segment ab touches or enters the polygon, else the smallest gap between them."""
    if point_in_polygon(a, polygon) or point_in_polygon(b, polygon):
        return 0.0
    edges = list(zip(polygon, polygon[1:] + polygon[:1]))
    if any(_segments_cross(a, b, c, d) for c, d in edges):
        return 0.0
    gaps = [point_segment_distance(v, a, b) for v in polygon]
    gaps += [point_segment_distance(a, c, d) for c, d in edges]
    gaps += [point_segment_distance(b, c, d) for c, d in edges]
    return min(gaps)


CAD_OFFSETS = REPO_ROOT / "project" / "sim" / "robot" / "cad_offsets.yaml"
PEN_TIP_PLACEHOLDER = (-0.08, 0.0)     # TEAM_BRIEF placeholder until W2 measures it


def pen_tip_offset() -> tuple[float, float]:
    """Pen tip (x forward, y left) from the axle centre, in meters. Read from W2's
    cad_offsets.yaml when it exists ({pen_tip: {x, y}}), else the placeholder."""
    try:
        import yaml
        data = yaml.safe_load(CAD_OFFSETS.read_text())
        tip = data["pen_tip"]
        return float(tip["x"]), float(tip.get("y", 0.0))
    except Exception:       # no file yet, no PyYAML, or another layout: use the placeholder
        return PEN_TIP_PLACEHOLDER


def pen_tip_position(x: float, y: float, heading_deg: float) -> tuple[float, float]:
    """Where the pen tip is on the drawing for an axle pose (x, y, heading)."""
    ox, oy = pen_tip_offset()
    h = math.radians(heading_deg)
    return (x + ox * math.cos(h) - oy * math.sin(h), y + ox * math.sin(h) + oy * math.cos(h))


def project_on_polyline(points, p) -> tuple[float, float]:
    """(distance along the polyline from its first point, perpendicular distance) of the
    point on it nearest to p. The along-distance is clamped to [0, length]. W8, 2026-11-21."""
    best = (math.inf, 0.0)               # (lateral, along)
    walked = 0.0
    for a, b in zip(points, points[1:]):
        ax, ay, bx, by = float(a[0]), float(a[1]), float(b[0]), float(b[1])
        seg = math.hypot(bx - ax, by - ay)
        if seg <= 0.0:
            continue
        t = ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / (seg * seg)
        t = min(max(t, 0.0), 1.0)
        lateral = math.hypot(p[0] - (ax + t * (bx - ax)), p[1] - (ay + t * (by - ay)))
        if lateral < best[0]:
            best = (lateral, walked + t * seg)
        walked += seg
    return best[1], best[0]


def square_polygon(x: float, y: float, size_m: float) -> list[list[float]]:
    """Axis-aligned square of side size_m centred on (x, y): how an unexpected object
    becomes an extra obstacle for re-planning (PL-6)."""
    h = size_m / 2
    return [[x - h, y - h], [x + h, y - h], [x + h, y + h], [x - h, y + h]]
