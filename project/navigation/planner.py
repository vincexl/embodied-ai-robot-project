"""Job planner: mission.json -> a full plan for the pen tip (PL-1, PL-3 to PL-7, SF-7).

Claude-written (2026-11-20). No ROS; nodes/planner_node.py publishes the result.

What it plans, per line (a polyline becomes one stroke per straight segment,
because the pen must be up for every turn):
  transit   base_link path from where the robot is to the approach start, pen up,
            keeping the robot's circumscribed circle + 5 cm away from every obstacle
            (visibility graph over offset obstacle corners), inside the mission bounds,
            and with a cost for crossing lines already drawn (fresh ink smears);
  turn      in place, pen up, to the line's heading; the swept footprint is checked;
  approach  drive on the line's own axis until the pen tip reaches the start point,
            so the heading has settled (the pen is BEHIND the axle: base_link leads);
  pen down  with the robot stopped at the start point;
  draw      to the end point, pen-down resent every 0.5 s by the executor;
  pen up    stopped at the end point, before anything else moves.
A line whose approach + draw sweep would touch an obstacle in both directions, or
that cannot be reached, is listed in "unplannable" with the reason (PL-7). Lines or
points outside the mission bounds are refused (SF-7).

Line order is greedy nearest start (PL-5): from the robot's position, the line end
(either direction) whose approach start is closest goes next. Done lines are left
out; partly drawn lines are resumed from the drawn intervals they report.
"""
from __future__ import annotations

import heapq
import json
import math
import time
from dataclasses import asdict, dataclass, field
from typing import Any

from .geometry import (Point, Pose, body_point, point_in_polygon, point_segment_distance,
                       polygon_edges, segment_polygon_distance, segment_segment_distance,
                       transform_polygon, wrap)
from .mission import Line, Mission, Obstacle, extra_obstacles
from .robot import RobotGeometry

PLAN_FORMAT = "w3-job-plan/1"


@dataclass
class PlannerParams:
    approach_m: float = 0.15        # pen-tip travel on the line's axis before the start point
    min_approach_m: float = 0.06    # shortest approach tried when a box leaves no room
    draw_margin_m: float = 0.01     # footprint clearance from obstacles while approaching/drawing
    transit_margin_m: float = 0.05  # PL-4: footprint + 5 cm during transits and turns
    object_margin_m: float = 0.20   # SF-4 / PL-6: footprint + 20 cm from unexpected objects, always
    smear_penalty_m: float = 1.0    # extra cost per crossing of a drawn line (PL-4 Should)
    wheel_half_track_m: float = 0.08  # a wheel passes this close to the path: counts as a crossing
    bounds_margin_m: float = 0.0    # base_link must stay this far inside the bounds (negative = may leave)
    min_piece_m: float = 0.01       # remaining pieces shorter than this are not redrawn
    resume_overlap_m: float = 0.003  # redraw this much of the drawn part when resuming
    max_back_off_m: float = 0.15    # reverse along the axis after a line if there is no room to turn
    v_draw: float = 0.05            # NV-4
    v_transit: float = 0.15
    v_approach: float = 0.05
    turn_rate: float = 0.5          # rad/s, for the time estimate
    pen_move_s: float = 0.6
    settle_s: float = 0.5


@dataclass
class Stroke:
    line_id: str
    index: int
    from_m: float                   # along the line, from its first point
    to_m: float
    pen_start: Point
    pen_end: Point
    heading: float
    base_approach: Point = (0.0, 0.0)
    base_draw_start: Point = (0.0, 0.0)
    base_draw_end: Point = (0.0, 0.0)
    back_off_m: float = 0.0
    approach_m: float = 0.0
    arrivals: list[float] = field(default_factory=list)   # headings the robot may arrive with
    options: list[tuple[float, Point, list[float]]] = field(default_factory=list)  # (approach, base, arrivals)
    base_exit: Point = (0.0, 0.0)
    transit: list[Point] = field(default_factory=list)
    transit_m: float = 0.0
    smear_crossings: int = 0
    turns: list[dict] = field(default_factory=list)

    @property
    def length(self) -> float:
        return math.dist(self.pen_start, self.pen_end)


def _r(p) -> list[float]:
    return [round(float(p[0]), 4), round(float(p[1]), 4)]


def _deg(a: float) -> float:
    return round(math.degrees(a), 2)


def _convex_hull(pts: list[Point]) -> list[Point]:
    pts = sorted(set(pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower: list[Point] = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[Point] = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def polygon_distance(a: list[Point], b: list[Point]) -> float:
    if any(point_in_polygon(p, b) for p in a) or any(point_in_polygon(p, a) for p in b):
        return 0.0
    return min(segment_segment_distance(e0, e1, f0, f1)
               for e0, e1 in polygon_edges(a) for f0, f1 in polygon_edges(b))


def point_polygon_distance(p: Point, poly: list[Point]) -> float:
    if point_in_polygon(p, poly):
        return 0.0
    return min(point_segment_distance(p, e0, e1) for e0, e1 in polygon_edges(poly))


class Planner:
    def __init__(self, mission: Mission, robot: RobotGeometry | None = None,
                 params: PlannerParams | None = None, extra: list[dict] | None = None) -> None:
        self.m = mission
        self.robot = robot or RobotGeometry()
        self.p = params or PlannerParams()
        self.obstacles: list[Obstacle] = list(mission.obstacles) + list(mission.landmarks) \
            + extra_obstacles(extra)
        self.req = self.robot.radius + self.p.transit_margin_m
        self._seg_cache: dict[tuple, float] = {}
        self._pt_cache: dict[tuple, float] = {}
        self._nodes = self._graph_nodes()

    # ----- clearance helpers ----------------------------------------------
    def clearance(self, p: Point) -> float:
        if not self.obstacles:
            return float("inf")
        key = (round(p[0], 6), round(p[1], 6))
        if key not in self._pt_cache:
            self._pt_cache[key] = min(point_polygon_distance(p, ob.polygon) - self._extra(ob)
                                      for ob in self.obstacles)
        return self._pt_cache[key]

    def seg_clearance(self, a: Point, b: Point) -> float:
        if not self.obstacles:
            return float("inf")
        key = (round(a[0], 6), round(a[1], 6), round(b[0], 6), round(b[1], 6))
        if key not in self._seg_cache:
            self._seg_cache[key] = min(segment_polygon_distance(a, b, ob.polygon) - self._extra(ob)
                                       for ob in self.obstacles)
        return self._seg_cache[key]

    def in_bounds(self, p: Point) -> bool:
        return self.m.in_bounds(p, -self.p.bounds_margin_m)

    def _extra(self, ob: Obstacle) -> float:
        """Extra clearance for inserted/detected objects (they get object_margin_m, not transit_margin_m)."""
        return 0.0 if ob.mapped else max(0.0, self.p.object_margin_m - self.p.transit_margin_m)

    def _margin(self, ob: Obstacle, margin: float) -> float:
        return margin if ob.mapped else max(margin, self.p.object_margin_m)

    def footprint_at(self, base: Point, heading: float) -> list[Point]:
        return transform_polygon((base[0], base[1], heading), self.robot.footprint)

    def sweep_clear(self, b0: Point, b1: Point, heading: float, margin: float) -> tuple[bool, str]:
        """Straight move with fixed heading: convex hull of the footprint at both ends."""
        hull = _convex_hull(self.footprint_at(b0, heading) + self.footprint_at(b1, heading))
        for ob in self.obstacles:
            mg = self._margin(ob, margin)
            if segment_polygon_distance(b0, b1, ob.polygon) >= self.robot.radius + mg:
                continue          # cannot touch: farther than the footprint reaches
            d = polygon_distance(hull, ob.polygon)
            if d < mg:
                return False, f"the robot body would pass {d * 100:.1f} cm from {ob.id} (need {mg * 100:.0f} cm)"
        return True, ""

    def turn_clear(self, base: Point, h0: float, h1: float, margin: float) -> tuple[bool, str]:
        """Turn in place from h0 to h1 (shortest way): footprint sampled every 5 deg."""
        dh = wrap(h1 - h0)
        n = max(1, int(abs(dh) / math.radians(5.0)) + 1)
        near = [ob for ob in self.obstacles
                if point_polygon_distance(base, ob.polygon) < self.robot.radius + self._margin(ob, margin)]
        for k in range(n + 1):
            if not near:
                break
            fp = self.footprint_at(base, h0 + dh * k / n)
            for ob in near:
                d = polygon_distance(fp, ob.polygon)
                if d < self._margin(ob, margin):
                    return False, f"no room to turn at ({base[0]:.2f}, {base[1]:.2f}): {d * 100:.1f} cm from {ob.id}"
        return True, ""

    # ----- transit: visibility graph --------------------------------------
    def _graph_nodes(self) -> list[Point]:
        """Points just outside the required clearance at each convex obstacle corner."""
        nodes: list[Point] = []
        for ob in self.obstacles:
            R = self.req + self._extra(ob) + 0.01
            if len(ob.polygon) == 2:          # wall segment: points beyond both ends
                (ax, ay), (bx_, by_) = ob.polygon
                L = math.hypot(bx_ - ax, by_ - ay) or 1.0
                ux, uy = (bx_ - ax) / L, (by_ - ay) / L
                for (ex, ey), sgn in (((ax, ay), -1.0), ((bx_, by_), 1.0)):
                    for side in (-1.0, 0.0, 1.0):
                        dx, dy = sgn * ux - side * uy, sgn * uy + side * ux
                        # along the wall's end (side 0), or diagonally past it (sides +-1)
                        n = math.hypot(dx, dy)
                        r = R if side == 0.0 else R * math.sqrt(2.0)
                        c = (ex + r * dx / n, ey + r * dy / n)
                        if self.in_bounds(c) and self.clearance(c) >= self.req:
                            nodes.append(c)
                continue
            pts = [e[0] for e in polygon_edges(ob.polygon)]
            n = len(pts)
            area2 = sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
            ccw = area2 > 0
            for i in range(n):
                prev, v, nxt = pts[i - 1], pts[i], pts[(i + 1) % n]
                normals = []
                for a, b in ((prev, v), (v, nxt)):
                    dx, dy = b[0] - a[0], b[1] - a[1]
                    L = math.hypot(dx, dy) or 1.0
                    normals.append((dy / L, -dx / L) if ccw else (-dy / L, dx / L))   # outward
                (n1x, n1y), (n2x, n2y) = normals
                bx, by = n1x + n2x, n1y + n2y
                bl = math.hypot(bx, by)
                cands = [(v[0] + R * n1x, v[1] + R * n1y), (v[0] + R * n2x, v[1] + R * n2y)]
                if bl > 1e-6:
                    cos_half = bl / 2.0
                    cands.append((v[0] + R / max(cos_half, 0.3) * bx / bl, v[1] + R / max(cos_half, 0.3) * by / bl))
                for c in cands:
                    if self.in_bounds(c) and self.clearance(c) >= self.req:
                        nodes.append(c)
        return nodes

    def _edge_cost(self, a: Point, b: Point, req_a: float, req_b: float,
                   drawn: list[tuple[Point, Point]]) -> tuple[float, int] | None:
        if not (self.in_bounds(a) and self.in_bounds(b)):
            return None
        if self.seg_clearance(a, b) < min(self.req, req_a, req_b) - 1e-9:
            return None
        crossings = sum(1 for c, d in drawn
                        if segment_segment_distance(a, b, c, d) < self.p.wheel_half_track_m)
        return math.dist(a, b) + crossings * self.p.smear_penalty_m, crossings

    def transit(self, start: Point, goal: Point,
                drawn: list[tuple[Point, Point]] | None = None) -> tuple[list[Point], int] | None:
        """Shortest collision-free base_link path start -> goal, or None."""
        drawn = drawn or []
        # the endpoints may sit closer than the transit clearance (the robot has just
        # drawn a line next to a box); edges leaving them may not get any closer
        req_s = min(self.req, self.clearance(start))
        req_g = min(self.req, self.clearance(goal))
        pts = [start, goal] + self._nodes
        reqs = [req_s, req_g] + [self.req] * len(self._nodes)
        best = {0: 0.0}
        prev: dict[int, tuple[int, int]] = {}
        heap = [(0.0, 0)]
        done = set()
        while heap:
            cost, i = heapq.heappop(heap)
            if i in done:
                continue
            done.add(i)
            if i == 1:
                break
            for j in range(len(pts)):
                if j in done or j == i:
                    continue
                e = self._edge_cost(pts[i], pts[j], reqs[i], reqs[j], drawn)
                if e is None:
                    continue
                c = cost + e[0]
                if c < best.get(j, float("inf")):
                    best[j] = c
                    prev[j] = (i, e[1])
                    heapq.heappush(heap, (c, j))
        if 1 not in done:
            return None
        path, crossings, k = [goal], 0, 1
        while k != 0:
            k, cr = prev[k]
            crossings += cr
            path.append(pts[k])
        path.reverse()
        return path, crossings

    # ----- strokes -----------------------------------------------------------
    def pieces(self, line: Line, drawn_intervals: list[list[float]] | None) -> list[tuple[float, float]]:
        """Parts of the line still to draw, as (from_m, to_m) along the line."""
        L = line.length
        if not drawn_intervals:
            return [(0.0, L)]
        ivs = sorted((max(0.0, min(a, b)), min(L, max(a, b))) for a, b in drawn_intervals)
        out, cur = [], 0.0
        for a, b in ivs:
            if a > cur + self.p.min_piece_m:
                out.append((cur, min(L, a + self.p.resume_overlap_m)))
            cur = max(cur, b - self.p.resume_overlap_m)
        if L - cur > self.p.min_piece_m:
            out.append((max(0.0, cur), L))
        return out

    def _point_at(self, line: Line, s: float) -> Point:
        acc = 0.0
        for a, b in zip(line.points, line.points[1:]):
            seg = math.dist(a, b)
            if s <= acc + seg or b == line.points[-1]:
                f = 0.0 if seg == 0 else max(0.0, min(1.0, (s - acc) / seg))
                return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]))
            acc += seg
        return line.points[-1]

    def strokes_for(self, line: Line, piece: tuple[float, float], reverse: bool) -> list[Stroke]:
        """Split a piece of a polyline at its vertices; reverse = draw from the far end."""
        cuts, acc = [piece[0]], 0.0
        for a, b in zip(line.points, line.points[1:]):
            acc += math.dist(a, b)
            if piece[0] + 1e-9 < acc < piece[1] - 1e-9:
                cuts.append(acc)
        cuts.append(piece[1])
        spans = [(cuts[i], cuts[i + 1]) for i in range(len(cuts) - 1) if cuts[i + 1] - cuts[i] > 1e-6]
        if reverse:
            spans = [(b, a) for a, b in reversed(spans)]
        out = []
        for k, (s0, s1) in enumerate(spans):
            p0, p1 = self._point_at(line, s0), self._point_at(line, s1)
            out.append(Stroke(line.id, k, round(s0, 4), round(s1, 4), p0, p1,
                              math.atan2(p1[1] - p0[1], p1[0] - p0[0])))
        return out

    def base_for_pen(self, pen: Point, heading: float) -> Point:
        px, py = self.robot.pen
        c, s = math.cos(heading), math.sin(heading)
        return (pen[0] - (c * px - s * py), pen[1] - (s * px + c * py))

    def check_stroke(self, st: Stroke) -> str:
        """Fill in the base_link points of a stroke; return a reason if it cannot be drawn.

        The approach is as long as the room allows, from approach_m down to
        min_approach_m: its start must leave room for a full turn in place."""
        h = st.heading
        c, s = math.cos(h), math.sin(h)
        for name, p in (("start", st.pen_start), ("end", st.pen_end)):
            if not self.m.in_bounds(p):
                return f"the line's {name} point ({p[0]:.2f}, {p[1]:.2f}) is outside the mission bounds"
        for ob in self.obstacles:
            if segment_polygon_distance(st.pen_start, st.pen_end, ob.polygon) < 1e-6:
                return f"the line crosses {ob.id}"
        st.base_draw_start = self.base_for_pen(st.pen_start, h)
        st.base_draw_end = self.base_for_pen(st.pen_end, h)
        if not self.in_bounds(st.base_draw_end):
            return (f"the robot's end position ({st.base_draw_end[0]:.2f}, {st.base_draw_end[1]:.2f}) "
                    "is outside the mission bounds")
        why = ""
        st.options = []
        n = max(1, int(round((self.p.approach_m - self.p.min_approach_m) / 0.03)))
        tries = [self.p.approach_m - k * (self.p.approach_m - self.p.min_approach_m) / n for k in range(n + 1)]
        for appr in tries:
            pen_appr = (st.pen_start[0] - appr * c, st.pen_start[1] - appr * s)
            st.base_approach = self.base_for_pen(pen_appr, h)
            st.approach_m = appr
            if not self.in_bounds(st.base_approach):
                why = (f"the approach start ({st.base_approach[0]:.2f}, {st.base_approach[1]:.2f}) "
                       "is outside the mission bounds")
                continue
            ok, w = self.sweep_clear(st.base_approach, st.base_draw_end, h, self.p.draw_margin_m)
            if not ok:
                why = f"approach and draw: {w}"
                continue
            st.arrivals = self.arrival_headings(st.base_approach, h)
            if not st.arrivals:
                why = (f"no room to turn onto the line at the approach start "
                       f"({st.base_approach[0]:.2f}, {st.base_approach[1]:.2f})")
                continue
            st.options.append((appr, st.base_approach, st.arrivals))
        if not st.options:
            return why
        st.approach_m, st.base_approach, st.arrivals = st.options[0]
        # room to turn after the line, if needed after backing off along the axis
        for back in [0.0, 0.05, 0.10, max(0.15, self.p.max_back_off_m)][:4]:
            if back > self.p.max_back_off_m + 1e-9:
                break
            exit_pt = (st.base_draw_end[0] - back * c, st.base_draw_end[1] - back * s)
            if self.clearance(exit_pt) >= self.robot.radius + self.p.transit_margin_m:
                st.back_off_m, st.base_exit = back, exit_pt
                return ""
        st.back_off_m, st.base_exit = 0.0, st.base_draw_end   # turn-checked later, with the real headings
        return ""

    def arrival_headings(self, base: Point, h: float) -> list[float]:
        """Headings (every 15 deg) from which the robot can turn in place to h at base."""
        out = []
        for k in range(24):
            phi = wrap(h + math.radians(15 * k))
            if self.turn_clear(base, phi, h, self.p.draw_margin_m)[0]:
                out.append(phi)
        return out

    def _arrive(self, here: Point, heading: float, st: Stroke,
                drawn: list[tuple[Point, Point]]) -> tuple[list[Point], int] | str:
        """Transit to the approach start, arriving with a heading that has room to turn."""
        goal = st.base_approach
        route = self.transit(here, goal, drawn)
        if route is not None:
            path, cross = route
            last = path[-2] if len(path) >= 2 else here
            phi = math.atan2(goal[1] - last[1], goal[0] - last[0]) if math.dist(last, goal) > 1e-4 else heading
            if self.turn_clear(goal, phi, st.heading, self.p.draw_margin_m)[0]:
                return path, cross
        else:
            phi = heading
        # lead-in: come in along a heading that can turn onto the line
        for arr in sorted(st.arrivals, key=lambda a: abs(wrap(a - phi))):
            for d in (0.08, 0.15, 0.25):
                pre = (goal[0] - d * math.cos(arr), goal[1] - d * math.sin(arr))
                if not self.in_bounds(pre) or not self.sweep_clear(pre, goal, arr, self.p.draw_margin_m)[0]:
                    continue
                r2 = self.transit(here, pre, drawn)
                if r2 is None:
                    continue
                path, cross = r2
                last = path[-2] if len(path) >= 2 else here
                phi2 = math.atan2(pre[1] - last[1], pre[0] - last[0]) if math.dist(last, pre) > 1e-4 else heading
                if not self.turn_clear(pre, phi2, arr, self.p.draw_margin_m)[0]:
                    continue
                return path + [goal], cross
        if route is None:
            return f"no collision-free transit to the approach start ({goal[0]:.2f}, {goal[1]:.2f})"
        return f"no room to turn onto the line at ({goal[0]:.2f}, {goal[1]:.2f}) from any reachable direction"

    # ----- the whole job ----------------------------------------------------
    def plan(self, start: Pose | None = None, done: list[str] | None = None,
             partial: dict[str, Any] | None = None, only: list[str] | None = None) -> dict:
        start = start or self.m.dock
        done = set(done or [])
        partial = dict(partial or {})
        drawn: list[tuple[Point, Point]] = []
        for ln in self.m.lines:
            if ln.id in done:
                drawn.extend(zip(ln.points, ln.points[1:]))
        unplannable, todo = [], []
        for ln in self.m.lines:
            if ln.id in done or (only is not None and ln.id not in only):
                continue
            iv = partial.get(ln.id)
            if isinstance(iv, (int, float)):
                iv = [[0.0, float(iv)]]
            pcs = self.pieces(ln, iv)
            if not pcs:
                done.add(ln.id)
                continue
            if any(not self.m.in_bounds(p) for p in ln.points):
                unplannable.append({"line_id": ln.id, "reason": "the line leaves the mission bounds (SF-7)"})
                continue
            todo.append((ln, pcs))

        pose = start
        jobs = []
        while todo:
            options, blocked = [], {}
            for ln, pcs in todo:
                for rev in (False, True):
                    strokes = [st for pc in (reversed(pcs) if rev else pcs)
                               for st in self.strokes_for(ln, pc, rev)]
                    bad = next((r for r in (self.check_stroke(st) for st in strokes) if r), "")
                    if bad:
                        blocked.setdefault(ln.id, []).append(f"{'reverse' if rev else 'forward'}: {bad}")
                    else:
                        options.append((math.dist(pose[:2], strokes[0].base_approach), ln, rev, strokes))
            for ln, _pcs in todo:
                if not any(o[1] is ln for o in options):
                    unplannable.append({"line_id": ln.id, "reason": "; ".join(blocked.get(ln.id, []))})
            todo = [t for t in todo if any(o[1] is t[0] for o in options)]
            options.sort(key=lambda o: o[0])
            chosen, route_errors = None, {}
            for _d, ln, rev, strokes in options:
                job = self._route(ln, strokes, rev, pose, drawn)
                if "error" in job:
                    route_errors.setdefault(ln.id, []).append(
                        f"{'reverse' if rev else 'forward'}: {job['error']}")
                    continue
                chosen = (ln, job, strokes)
                break
            if chosen is None:
                # nothing left is reachable from here
                for ln, _pcs in todo:
                    unplannable.append({"line_id": ln.id, "reason": "; ".join(route_errors.get(ln.id, []))})
                break
            ln, job, strokes = chosen
            jobs.append(job)
            last = strokes[-1]
            pose = (last.base_exit[0], last.base_exit[1], last.heading)
            drawn.extend((st.pen_start, st.pen_end) for st in strokes)
            todo = [t for t in todo if t[0] is not ln]
        return self._assemble(jobs, unplannable, sorted(done), start)

    def _route(self, ln: Line, strokes: list[Stroke], rev: bool, pose: Pose,
               drawn: list[tuple[Point, Point]]) -> dict:
        here, heading = (pose[0], pose[1]), pose[2]
        for st in strokes:
            route: tuple[list[Point], int] | str = "no approach option"
            for appr, base, arrivals in st.options:     # longest approach first
                st.approach_m, st.base_approach, st.arrivals = appr, base, arrivals
                route = self._arrive(here, heading, st, drawn)
                if not isinstance(route, str):
                    break
            if isinstance(route, str):
                return {"error": route}
            path, cross = route
            st.transit, st.smear_crossings = path, cross
            st.transit_m = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
            st.turns = []
            h = heading
            for a, b in zip(path, path[1:]):
                if math.dist(a, b) < 1e-4:
                    continue
                hb = math.atan2(b[1] - a[1], b[0] - a[0])
                # graph corners are built with the transit margin; the start, the goal and
                # lead-in points are checked with the drawing margin
                margin = self.p.transit_margin_m if a in self._nodes else self.p.draw_margin_m
                ok, why = self.turn_clear(a, h, hb, margin)
                if not ok:
                    return {"error": why}
                st.turns.append({"at": _r(a), "from_deg": _deg(h), "to_deg": _deg(hb)})
                h = hb
            ok, why = self.turn_clear(st.base_approach, h, st.heading, self.p.draw_margin_m)
            if not ok:
                return {"error": why}
            st.turns.append({"at": _r(st.base_approach), "from_deg": _deg(h), "to_deg": _deg(st.heading)})
            here, heading = st.base_exit, st.heading
            drawn = drawn + [(st.pen_start, st.pen_end)]
        return {"line_id": ln.id, "length_m": round(ln.length, 4), "direction": "reverse" if rev else "forward",
                "strokes": [self._stroke_json(st) for st in strokes]}

    def _stroke_json(self, st: Stroke) -> dict:
        return {
            "index": st.index, "from_m": st.from_m, "to_m": st.to_m, "heading_deg": _deg(st.heading),
            "transit": {"path": [_r(p) for p in st.transit], "length_m": round(st.transit_m, 4),
                        "smear_crossings": st.smear_crossings},
            "turns": st.turns,
            "approach": {"base_start": _r(st.base_approach), "base_end": _r(st.base_draw_start),
                         "length_m": round(st.approach_m, 4)},
            "pen_down": {"pen_at": _r(st.pen_start), "base_at": _r(st.base_draw_start)},
            "draw": {"pen_start": _r(st.pen_start), "pen_end": _r(st.pen_end),
                     "base_start": _r(st.base_draw_start), "base_end": _r(st.base_draw_end),
                     "length_m": round(st.length, 4)},
            "pen_up": {"pen_at": _r(st.pen_end), "base_at": _r(st.base_draw_end)},
            "exit": {"back_off_m": round(st.back_off_m, 3), "base_to": _r(st.base_exit)},
        }

    def _assemble(self, jobs: list[dict], unplannable: list[dict], done: list[str], start: Pose) -> dict:
        p = self.p
        draw = sum(s["draw"]["length_m"] for j in jobs for s in j["strokes"])
        transit = sum(s["transit"]["length_m"] for j in jobs for s in j["strokes"])
        back = sum(s["exit"]["back_off_m"] for j in jobs for s in j["strokes"])
        n_strokes = sum(len(j["strokes"]) for j in jobs)
        turn_rad = sum(abs(wrap(math.radians(t["to_deg"] - t["from_deg"])))
                       for j in jobs for s in j["strokes"] for t in s["turns"])
        n_turns = sum(1 for j in jobs for s in j["strokes"] for t in s["turns"]
                      if abs(t["to_deg"] - t["from_deg"]) > 0.5)
        appr = sum(s["approach"]["length_m"] for j in jobs for s in j["strokes"])
        est = (draw / p.v_draw + transit / p.v_transit + (appr + back) / p.v_approach
               + turn_rad / p.turn_rate + n_strokes * (2 * p.pen_move_s + 4 * p.settle_s + 6.0))
        smear = sum(s["transit"]["smear_crossings"] for j in jobs for s in j["strokes"])
        return {
            "format": PLAN_FORMAT, "plan": self.m.plan, "mission_sha256": self.m.sha256,
            "created_unix": round(time.time(), 1),
            "start_pose": {"x": round(start[0], 4), "y": round(start[1], 4), "heading_deg": _deg(start[2])},
            "robot": {"pen_tip": list(self.robot.pen), "footprint": [list(p) for p in self.robot.footprint],
                      "radius_m": round(self.robot.radius, 4), "source": self.robot.source},
            "params": asdict(p),
            "obstacles": [{"id": o.id, "mapped": o.mapped} for o in self.obstacles],
            "order": [j["line_id"] for j in jobs],
            "jobs": jobs, "unplannable": unplannable, "done": done,
            "summary": {"lines": len(jobs), "strokes": n_strokes, "draw_m": round(draw, 3),
                        "transit_m": round(transit, 3), "turns": n_turns,
                        "turn_deg": round(math.degrees(turn_rad), 1), "smear_crossings": smear,
                        "est_time_s": round(est, 1)},
        }


def plan_summary_text(plan: dict) -> str:
    """Human-readable summary for the agent's terminal (PL-1)."""
    s = plan["summary"]
    lines = [f"Job plan for '{plan['plan']}': {s['lines']} line(s) in this order: "
             f"{', '.join(plan['order']) or '(none)'}"]
    for j in plan["jobs"]:
        for st in j["strokes"]:
            d = st["draw"]
            lines.append(
                f"  {j['line_id']}#{st['index']}: transit {st['transit']['length_m']:.2f} m "
                f"({len(st['transit']['path']) - 1} leg(s), {len(st['turns'])} turn(s), pen up) -> "
                f"approach {st['approach']['length_m']:.2f} m on the line axis -> pen down at "
                f"({d['pen_start'][0]:.3f}, {d['pen_start'][1]:.3f}) -> draw {d['length_m']:.3f} m at "
                f"{st['heading_deg']:.1f} deg -> pen up at ({d['pen_end'][0]:.3f}, {d['pen_end'][1]:.3f})")
    for u in plan["unplannable"]:
        lines.append(f"  NOT PLANNABLE {u['line_id']}: {u['reason']}")
    if plan["done"]:
        lines.append(f"  already done: {', '.join(plan['done'])}")
    lines.append(f"Total: draw {s['draw_m']:.2f} m, transit {s['transit_m']:.2f} m, {s['turns']} turns "
                 f"({s['turn_deg']:.0f} deg), {s['smear_crossings']} crossing(s) of drawn lines, "
                 f"estimated time {s['est_time_s'] / 60:.1f} min")
    return "\n".join(lines)


def save_plan(plan: dict, path) -> None:
    with open(path, "w") as f:
        json.dump(plan, f, indent=1)
