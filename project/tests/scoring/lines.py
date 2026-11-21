"""Line accuracy: straightness, end-point position and heading (AC-1..AC-3).

Claude-written, 2026-11-20.

All inputs are in the drawing frame (= ROS map frame), meters. Results are in
millimeters and degrees, because the thresholds (decision D1) are stated so.

Definitions (REQUIREMENTS.md section 4):
  straightness  largest perpendicular distance of the drawn points from their
                own best-fit straight line (total least squares), plus the RMS.
                AC-1 applies only to lines of at least 0.5 m.
  position      distance of each drawn end point from the drawing's end point.
  heading       angle between the drawn line's best-fit direction and the
                drawing's line, in (-90, 90] degrees.

A mission line may be a polyline (FP-5). The pen is lifted at every turn
(PL-3), so each segment is drawn as its own stroke and is scored on its own;
the line's result is its worst segment.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

# Decision D1: pass and target thresholds.
PASS = {"straightness_mm": 3.0, "position_mm": 20.0, "heading_deg": 1.0}
TARGET = {"straightness_mm": 1.5, "position_mm": 10.0, "heading_deg": 0.5}
AC1_MIN_LENGTH_M = 0.5      # AC-1 is defined only for lines of at least 0.5 m
EPS = 1e-9                  # a value exactly at a threshold passes despite rounding
STRAY_STROKE_MM = 50.0      # a stroke farther than this from every segment is stray ink


@dataclass
class SegmentScore:
    line_id: str
    segment: int
    planned_start: list
    planned_end: list
    n_points: int
    drawn: bool
    length_planned_m: float
    length_drawn_m: float = 0.0
    straightness_max_mm: float = math.nan
    straightness_rms_mm: float = math.nan
    start_error_mm: float = math.nan
    end_error_mm: float = math.nan
    position_error_mm: float = math.nan     # the worse of the two end points
    heading_error_deg: float = math.nan
    lateral_offset_mm: float = math.nan     # signed offset of the drawn midpoint, + = left of the planned direction
    ac1_applicable: bool = True
    passed: dict = field(default_factory=dict)
    on_target: dict = field(default_factory=dict)
    line_passed: bool = False


def fit_line(points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Total-least-squares line through points: (centroid, unit direction)."""
    pts = np.asarray(points, float)
    if pts.shape[0] < 2:
        raise ValueError("need at least two points to fit a line")
    c = pts.mean(axis=0)
    # The first right-singular vector is the direction of largest spread.
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    d = vt[0]
    return c, d / np.linalg.norm(d)


def perpendicular_residuals(points: np.ndarray, c: np.ndarray, d: np.ndarray) -> np.ndarray:
    """Signed perpendicular distance of each point from the line (c, d); + = left of d."""
    rel = np.asarray(points, float) - c
    return d[0] * rel[:, 1] - d[1] * rel[:, 0]


def straightness(points: np.ndarray) -> tuple[float, float]:
    """(max |residual|, RMS residual) in meters from the drawn line's own best fit."""
    c, d = fit_line(points)
    r = perpendicular_residuals(points, c, d)
    return float(np.max(np.abs(r))), float(np.sqrt(np.mean(r ** 2)))


def signed_angle_deg(d_drawn: np.ndarray, d_planned: np.ndarray) -> float:
    """Angle from the planned direction to the drawn direction, folded to (-90, 90]."""
    a = math.degrees(math.atan2(d_planned[0] * d_drawn[1] - d_planned[1] * d_drawn[0],
                                float(np.dot(d_planned, d_drawn))))
    # A fitted direction has no sign: fold so 179 deg reads as -1 deg.
    while a > 90.0:
        a -= 180.0
    while a <= -90.0:
        a += 180.0
    return a


def drawn_end_points(points: np.ndarray, p0: np.ndarray, p1: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The ink's two extreme points along the planned direction, matched to (p0, p1).

    The extreme points are actual drawn points, not projections: an end point
    that is off to the side counts in AC-2."""
    u = (p1 - p0) / np.linalg.norm(p1 - p0)
    s = (np.asarray(points, float) - p0) @ u
    return points[int(np.argmin(s))], points[int(np.argmax(s))]


def score_segment(points: np.ndarray, p0, p1, line_id: str = "", segment: int = 0,
                  line_length_m: float | None = None) -> SegmentScore:
    """Score drawn points against one planned segment p0 -> p1 (meters)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    pts = np.asarray(points, float).reshape(-1, 2)
    length = float(np.linalg.norm(p1 - p0))
    full = line_length_m if line_length_m is not None else length
    sc = SegmentScore(line_id=line_id, segment=segment, planned_start=p0.tolist(),
                      planned_end=p1.tolist(), n_points=int(pts.shape[0]),
                      drawn=pts.shape[0] >= 2, length_planned_m=length,
                      ac1_applicable=full >= AC1_MIN_LENGTH_M)
    if not sc.drawn:
        sc.passed = {k: False for k in PASS}
        sc.on_target = {k: False for k in TARGET}
        return sc
    u = (p1 - p0) / length
    smax, srms = straightness(pts)
    c, d = fit_line(pts)
    a, b = drawn_end_points(pts, p0, p1)
    sc.length_drawn_m = float(np.linalg.norm(b - a))
    sc.straightness_max_mm = smax * 1000.0
    sc.straightness_rms_mm = srms * 1000.0
    sc.start_error_mm = float(np.linalg.norm(a - p0)) * 1000.0
    sc.end_error_mm = float(np.linalg.norm(b - p1)) * 1000.0
    sc.position_error_mm = max(sc.start_error_mm, sc.end_error_mm)
    sc.heading_error_deg = signed_angle_deg(d, u)
    mid = (a + b) / 2.0
    sc.lateral_offset_mm = float(u[0] * (mid - p0)[1] - u[1] * (mid - p0)[0]) * 1000.0
    vals = {"straightness_mm": sc.straightness_max_mm, "position_mm": sc.position_error_mm,
            "heading_deg": abs(sc.heading_error_deg)}
    sc.passed = {k: bool(vals[k] <= PASS[k] + EPS) for k in PASS}
    sc.on_target = {k: bool(vals[k] <= TARGET[k] + EPS) for k in TARGET}
    if not sc.ac1_applicable:       # AC-1 does not apply; do not fail the line on it
        sc.passed["straightness_mm"] = True
    sc.line_passed = all(sc.passed.values())
    return sc


def segments_of(line: dict) -> list[tuple[np.ndarray, np.ndarray]]:
    pts = [np.asarray(p, float) for p in line["points"]]
    return [(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]


def point_segment_distance(points: np.ndarray, p0: np.ndarray, p1: np.ndarray) -> np.ndarray:
    v = p1 - p0
    t = np.clip(((points - p0) @ v) / float(v @ v), 0.0, 1.0)
    return np.linalg.norm(points - (p0 + t[:, None] * v), axis=1)


def split_strokes(trace: np.ndarray, pen_down: np.ndarray | None = None,
                  t: np.ndarray | None = None, max_gap_s: float = 0.5,
                  max_jump_m: float = 0.02) -> list[np.ndarray]:
    """Split a pen trace into strokes: runs of pen-down points with no time gap or jump.

    trace is N x 2 (x, y). If pen_down is None every point is treated as down."""
    trace = np.asarray(trace, float).reshape(-1, 2)
    n = trace.shape[0]
    down = np.ones(n, bool) if pen_down is None else np.asarray(pen_down).astype(bool)
    strokes, cur = [], []
    for i in range(n):
        if not down[i]:
            if cur:
                strokes.append(np.array(cur))
            cur = []
            continue
        if cur:
            jump = np.linalg.norm(trace[i] - cur[-1]) > max_jump_m
            gap = t is not None and (t[i] - t[i - 1]) > max_gap_s
            if jump or gap:
                strokes.append(np.array(cur))
                cur = []
        cur.append(trace[i])
    if cur:
        strokes.append(np.array(cur))
    return [s for s in strokes if s.shape[0] >= 2]


def assign_strokes(strokes: list[np.ndarray], mission_lines: list[dict]):
    """Give each stroke to the planned segment it lies closest to (mean distance).

    Returns ({(line_id, seg): points}, [stray strokes])."""
    segs = [(ln["id"], k, p0, p1) for ln in mission_lines for k, (p0, p1) in enumerate(segments_of(ln))]
    found: dict = {}
    stray = []
    for s in strokes:
        dists = [float(np.mean(point_segment_distance(s, p0, p1))) for _, _, p0, p1 in segs]
        j = int(np.argmin(dists))
        if dists[j] * 1000.0 > STRAY_STROKE_MM:
            stray.append(s)
            continue
        key = (segs[j][0], segs[j][1])
        found[key] = s if key not in found else np.vstack([found[key], s])
    return found, stray


def score_line(drawn_by_segment: dict, line: dict) -> dict:
    """Score every segment of one mission line; the line passes if all segments pass."""
    segs = segments_of(line)
    length = float(line.get("length_m") or sum(np.linalg.norm(b - a) for a, b in segs))
    scores = []
    for k, (p0, p1) in enumerate(segs):
        pts = drawn_by_segment.get((line["id"], k), np.zeros((0, 2)))
        scores.append(score_segment(pts, p0, p1, line["id"], k, length))
    worst = {
        "straightness_max_mm": _nanmax([s.straightness_max_mm for s in scores]),
        "straightness_rms_mm": _nanmax([s.straightness_rms_mm for s in scores]),
        "position_error_mm": _nanmax([s.position_error_mm for s in scores]),
        "heading_error_deg": _nanmax([abs(s.heading_error_deg) for s in scores]),
    }
    return {"line_id": line["id"], "length_m": length,
            "drawn": all(s.drawn for s in scores),
            "passed": all(s.line_passed for s in scores),
            "on_target": all(all(s.on_target.values()) for s in scores),
            "worst": worst, "segments": [asdict(s) for s in scores]}


def score_trace(trace: np.ndarray, mission: dict, pen_down=None, t=None,
                line_ids: list | None = None) -> dict:
    """Score a whole pen trace against all lines of a mission.

    line_ids: optional per-point line id (from the ground-truth logger); when
    given, points are grouped by it instead of by nearest segment."""
    lines = mission["lines"]
    if line_ids is not None:
        trace = np.asarray(trace, float)
        down = np.ones(len(trace), bool) if pen_down is None else np.asarray(pen_down).astype(bool)
        drawn = {}
        for ln in lines:
            mask = down & (np.asarray(line_ids) == ln["id"])
            strokes = split_strokes(trace[mask])
            got, _ = assign_strokes(strokes, [ln])
            drawn.update(got)
        stray = []
    else:
        strokes = split_strokes(trace, pen_down, t)
        drawn, stray = assign_strokes(strokes, lines)
    results = [score_line(drawn, ln) for ln in lines]
    return {"thresholds": {"pass": PASS, "target": TARGET},
            "lines": results,
            "stray_strokes": len(stray),
            "all_passed": all(r["passed"] for r in results) and not stray}


def _nanmax(vals) -> float:
    v = [x for x in vals if not (isinstance(x, float) and math.isnan(x))]
    return float(max(v)) if v else math.nan
