"""Check a parsed plan and report every problem in plain words (FP-4).

Claude-written (2026-11-20), workstream W1.

Errors stop the conversion; warnings are shown but the plan still converts.

  error    no lines to mark, duplicate line ids, a line shorter than 5 cm, a line that
           crosses an obstacle, a line closer to an obstacle than the robot's half-width
           (the robot cannot reach it), a line or the dock outside the drawing area, the dock
           inside an obstacle, no dock pose (reader), no units (reader)
  warning  missing optional layers, untagged lines (reader), unsupported entities (reader),
           a line closer than 0.15 m to an obstacle or the area edge, an obstacle too low for
           the lidar, too few lidar landmarks seen along a line (RW-2)
"""
from __future__ import annotations

import math

import numpy as np

from .dxf_reader import (LAYER_BOUNDARY, LAYER_COLUMNS, LAYER_EQUIPMENT, LAYER_MARKING,
                         LAYER_START, LAYER_WALLS, Issue, ParsedPlan, Shape)
from .geometry import (Point, Segment, bbox, path_length, point_in_polygon,
                       point_segment_distance, segment_distance, segments_intersect, segments_of)

# Robot footprint is about 0.20 x 0.18 m. Use the larger side so the check is conservative.
ROBOT_HALF_WIDTH_M = 0.10
CLEARANCE_WARN_M = 0.15
MIN_LINE_M = 0.05
EXTENT_MARGIN_M = 0.5           # bounds margin when the drawing has no BOUNDARY and no WALLS

# Lidar (RPLIDAR C1, as in the requirements): beam about 0.127 m above the floor
LIDAR_BEAM_HEIGHT_M = 0.127
LIDAR_MIN_VISIBLE_HEIGHT_M = 0.15
LIDAR_RANGE_M = (0.12, 12.0)
LIDAR_BINS = 720
LIDAR_AHEAD_OF_PEN_M = 0.141    # lidar 0.061 m ahead of the axle, pen tip 0.08 m behind it
MIN_HITS_PER_FACE = 3
MIN_FACES = 3
MIN_FACE_ANGLE_DEG = 20.0


def shape_segments(sh: Shape) -> list[Segment]:
    return segments_of(sh.points, closed=sh.kind in ("polygon", "circle"))


def is_closed(sh: Shape) -> bool:
    return sh.kind in ("polygon", "circle")


def plan_bounds(plan: ParsedPlan) -> tuple[list[Point], str]:
    """The area the robot must stay in, as a ring, and where it came from.

    BOUNDARY outline if drawn; else the extent of the WALLS; else the extent of everything
    robot-facing plus a margin.
    """
    if plan.boundary:
        return plan.boundary, "boundary"
    walls = [p for sh in plan.shapes if sh.layer == LAYER_WALLS for p in sh.points]
    if walls:
        x0, y0, x1, y1 = bbox(walls)
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], "walls"
    pts = [p for sh in plan.shapes for p in sh.points] + [p for ln in plan.lines for p in ln.points]
    if plan.dock:
        pts.append((plan.dock.x, plan.dock.y))
    if not pts:
        return [], "none"
    x0, y0, x1, y1 = bbox(pts)
    m = EXTENT_MARGIN_M
    return [(x0 - m, y0 - m), (x1 + m, y0 - m), (x1 + m, y1 + m), (x0 - m, y1 + m)], "extents"


def validate(plan: ParsedPlan) -> list[Issue]:
    """Run every plan-level check and append the results to plan.issues. Returns the new issues."""
    before = len(plan.issues)
    if plan.errors and not plan.units:
        return []  # unreadable or no units: geometry is meaningless
    _check_layers(plan)
    _check_lines(plan)
    _check_obstacles(plan)
    _check_dock(plan)
    if not plan.errors:
        _check_landmark_visibility(plan)
    return plan.issues[before:]


def _check_layers(plan: ParsedPlan) -> None:
    if LAYER_MARKING not in plan.layers:
        plan.error("no_marking_layer", f"The drawing has no {LAYER_MARKING} layer, so there is nothing "
                   "to mark. Put the lines to draw on that layer.")
    elif not plan.lines:
        plan.error("no_lines", f"Layer {LAYER_MARKING} has no lines to mark (LINE or LWPOLYLINE).")
    for layer in (LAYER_WALLS, LAYER_EQUIPMENT, LAYER_COLUMNS, LAYER_START):
        if layer not in plan.layers:
            plan.warn("missing_layer", f"Layer {layer} is missing.")
    if not any(sh.layer in (LAYER_WALLS, LAYER_EQUIPMENT, LAYER_COLUMNS) for sh in plan.shapes):
        plan.warn("no_landmarks", "There are no walls, equipment or columns, so the lidar has "
                  "nothing in the drawing to locate itself against.")
    if LAYER_BOUNDARY not in plan.layers and not any(sh.layer == LAYER_WALLS for sh in plan.shapes):
        plan.warn("no_area", f"No {LAYER_BOUNDARY} outline and no walls: the allowed area is the "
                  f"drawing's extent plus {EXTENT_MARGIN_M} m.")


def _check_lines(plan: ParsedPlan) -> None:
    ids = [ln.id for ln in plan.lines]
    for dup in sorted({i for i in ids if ids.count(i) > 1}):
        plan.error("duplicate_id", f"Line id {dup} is used {ids.count(dup)} times; each line needs its own id.")
    ring, _ = plan_bounds(plan)
    for ln in plan.lines:
        length = path_length(ln.points)
        if length < MIN_LINE_M:
            plan.error("short_line", f"Line {ln.id} is {length * 100:.1f} cm long; lines must be at "
                       f"least {MIN_LINE_M * 100:.0f} cm.")
            continue
        _check_line_vs_obstacles(plan, ln.id, ln.points)
        if ring:
            _check_line_vs_area(plan, ln.id, ln.points, ring)


def _check_line_vs_obstacles(plan: ParsedPlan, lid: str, pts: list[Point]) -> None:
    segs = segments_of(pts, closed=False)
    for sh in plan.shapes:
        ssegs = shape_segments(sh)
        crosses = any(segments_intersect(a, b) for a in segs for b in ssegs) or \
            (is_closed(sh) and any(point_in_polygon(p, sh.points) for p in pts))
        if crosses:
            plan.error("crosses_obstacle", f"Line {lid} crosses {sh.id} on {sh.layer}; the robot "
                       "cannot draw through an obstacle.")
            continue
        gap = min(segment_distance(a, b) for a in segs for b in ssegs)
        if gap < ROBOT_HALF_WIDTH_M:
            plan.error("too_close", f"Line {lid} passes {gap * 100:.1f} cm from {sh.id} on {sh.layer}; "
                       f"the robot is {ROBOT_HALF_WIDTH_M * 200:.0f} cm wide, so it cannot reach the line.")
        elif gap < CLEARANCE_WARN_M:
            plan.warn("close", f"Line {lid} passes {gap * 100:.1f} cm from {sh.id} on {sh.layer} "
                      f"(less than {CLEARANCE_WARN_M * 100:.0f} cm); the robot will pass close to it.")


def _check_line_vs_area(plan: ParsedPlan, lid: str, pts: list[Point], ring: list[Point]) -> None:
    if not all(point_in_polygon(p, ring) for p in pts):
        plan.error("outside_area", f"Line {lid} goes outside the drawing area; the robot may not leave it.")
        return
    gap = min(point_segment_distance(p, e) for e in segments_of(ring, True) for p in pts)
    gap = min(gap, min(segment_distance(a, e) for a in segments_of(pts, False)
                       for e in segments_of(ring, True)))
    if gap < ROBOT_HALF_WIDTH_M:
        plan.error("too_close_edge", f"Line {lid} is {gap * 100:.1f} cm from the edge of the area; the "
                   "robot would have to leave the area to draw it.")
    elif gap < CLEARANCE_WARN_M:
        plan.warn("close_edge", f"Line {lid} is {gap * 100:.1f} cm from the edge of the area "
                  f"(less than {CLEARANCE_WARN_M * 100:.0f} cm).")


def _check_obstacles(plan: ParsedPlan) -> None:
    for sh in plan.shapes:
        if sh.height_m < LIDAR_MIN_VISIBLE_HEIGHT_M:
            plan.warn("low_obstacle", f"{sh.id} on {sh.layer} is {sh.height_m * 100:.0f} cm tall; the lidar "
                      f"beam is {LIDAR_BEAM_HEIGHT_M * 100:.1f} cm above the floor, so it will not see it.")


def _check_dock(plan: ParsedPlan) -> None:
    d = plan.dock
    if d is None:
        if not any(i.code == "no_dock" for i in plan.issues):  # the reader normally reports it
            plan.error("no_dock", f"No dock pose on layer {LAYER_START}.")
        return
    p = (d.x, d.y)
    ring, _ = plan_bounds(plan)
    if ring and not point_in_polygon(p, ring):
        plan.error("dock_outside", "The dock pose is outside the drawing area.")
    for sh in plan.shapes:
        if is_closed(sh) and point_in_polygon(p, sh.points):
            plan.error("dock_in_obstacle", f"The dock pose is inside {sh.id} on {sh.layer}.")
        elif min(point_segment_distance(p, s) for s in shape_segments(sh)) < ROBOT_HALF_WIDTH_M:
            plan.warn("dock_close", f"The dock pose is less than {ROBOT_HALF_WIDTH_M * 100:.0f} cm from "
                      f"{sh.id} on {sh.layer}; the robot may not fit there.")


# ---------- RW-2: can the lidar fix the position along every line? ----------

def visible_faces(origin: Point, seg_a: np.ndarray, seg_b: np.ndarray) -> dict[int, int]:
    """Cast LIDAR_BINS rays from origin; return {segment index: number of rays it returns}.

    A ray returns the nearest segment it hits; returns nearer than the minimum range are
    dropped, as the real driver does.
    """
    ang = np.arange(LIDAR_BINS) * (2 * np.pi / LIDAR_BINS)
    d = np.stack([np.cos(ang), np.sin(ang)], axis=1)              # (R, 2)
    e = seg_b - seg_a                                              # (N, 2)
    w = seg_a - np.asarray(origin)                                 # (N, 2)
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]   # (R, N)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / den
        u = (w[None, :, 0] * d[:, None, 1] - w[None, :, 1] * d[:, None, 0]) / den
    ok = (np.abs(den) > 1e-12) & (u >= 0) & (u <= 1) & (t > 0)
    t = np.where(ok, t, np.inf)
    nearest = np.argmin(t, axis=1)
    rng = t[np.arange(LIDAR_BINS), nearest]
    keep = (rng >= LIDAR_RANGE_M[0]) & (rng <= LIDAR_RANGE_M[1])
    idx, counts = np.unique(nearest[keep], return_counts=True)
    return dict(zip(idx.tolist(), counts.tolist()))


def face_check(origin: Point, seg_a: np.ndarray, seg_b: np.ndarray) -> tuple[int, float]:
    """(faces seen with enough returns, largest angle between any two of them in degrees, 0-90)."""
    hits = visible_faces(origin, seg_a, seg_b)
    faces = [i for i, n in hits.items() if n >= MIN_HITS_PER_FACE]
    angles = [math.degrees(math.atan2(*(seg_b[i] - seg_a[i])[::-1])) % 180 for i in faces]
    spread = 0.0
    for i, a in enumerate(angles):
        for b in angles[i + 1:]:
            diff = abs(a - b) % 180
            spread = max(spread, min(diff, 180 - diff))
    return len(faces), spread


def _sample_line(pts: list[Point], step: float) -> list[tuple[Point, Point]]:
    """(point, unit direction) every `step` meters along the line, end points included."""
    out = []
    for a, b in zip(pts, pts[1:]):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        u = ((b[0] - a[0]) / length, (b[1] - a[1]) / length)
        n = max(1, math.ceil(length / step))
        out += [((a[0] + u[0] * length * k / n, a[1] + u[1] * length * k / n), u) for k in range(n + 1)]
    return out


def landmark_segments(plan: ParsedPlan) -> tuple[np.ndarray, np.ndarray]:
    segs = [s for sh in plan.shapes if sh.height_m >= LIDAR_MIN_VISIBLE_HEIGHT_M
            for s in shape_segments(sh)]
    if not segs:
        return np.zeros((0, 2)), np.zeros((0, 2))
    return np.array([s[0] for s in segs], float), np.array([s[1] for s in segs], float)


def _check_landmark_visibility(plan: ParsedPlan) -> None:
    seg_a, seg_b = landmark_segments(plan)
    if len(seg_a) == 0 or not plan.lines:
        return
    total = sum(path_length(ln.points) for ln in plan.lines)
    step = max(0.05, total / 400)  # caps the work on large plans
    for ln in plan.lines:
        worst = None
        for p, u in _sample_line(ln.points, step):
            # the lidar is ahead of the pen tip; the planner may draw the line either way
            for sign in (1, -1):
                o = (p[0] + sign * u[0] * LIDAR_AHEAD_OF_PEN_M, p[1] + sign * u[1] * LIDAR_AHEAD_OF_PEN_M)
                n, spread = face_check(o, seg_a, seg_b)
                if n < MIN_FACES or spread < MIN_FACE_ANGLE_DEG:
                    worst = (o, n, spread)
                    break
            if worst:
                break
        if worst:
            o, n, spread = worst
            plan.warn("weak_landmarks", f"Near ({o[0]:.2f}, {o[1]:.2f}) on line {ln.id} the lidar sees "
                      f"{n} landmark faces at most {spread:.0f} deg apart; it needs at least {MIN_FACES} "
                      f"faces that are not all parallel to fix its position. Add or move a box.")
