"""Stub planner and line executor, standing in for W3's navigation.agent_api.

Claude-written (2026-11-20). Same functions as nav_adapter.py documents. Good
enough to exercise the agent: greedy nearest-start order (PL-5), pen-tip
approach points (PL-3), and the "not plannable" checks (PL-7) against the
mission obstacles plus any extra obstacles. Transits are straight segments: the
stub does not route around anything, so a blocked transit makes the line not
plannable. execute_line moves the stub robot's pose to the line end at once.
It never publishes on ROS.
"""
from __future__ import annotations

import math

from mission import pen_tip_offset, point_in_polygon, polyline_length, segment_polygon_distance

DRAW_SPEED = 0.05          # m/s (NV-4 default)
TRANSIT_SPEED = 0.15       # m/s
TURN_TIME_S = 3.0          # one turn in place, settle included
PEN_MOVE_S = 0.6
APPROACH_M = 0.15          # straight run-in on the line's axis before the pen goes down
CLEARANCE_M = 0.09 + 0.05  # robot half-width + PL-4 margin
OBJECT_CLEARANCE_M = 0.09 + 0.20   # an unexpected object the operator planned around


def _unit(a, b):
    d = math.dist(a, b)
    return ((b[0] - a[0]) / d, (b[1] - a[1]) / d) if d else (1.0, 0.0)


def _blocked(segment, obstacles) -> str | None:
    a, b = segment
    for obs in obstacles:
        need = OBJECT_CLEARANCE_M if obs.get("source") == "unexpected" else CLEARANCE_M
        gap = segment_polygon_distance(a, b, obs["polygon"])
        if gap < need:
            return f"{obs['id']} ({gap:.2f} m, needs {need:.2f} m)"
    return None


def made_up_scores(settings: dict, n: int) -> dict:
    """Camera scores of a line for the stub. NOT measurements: an invented car on which a
    faster stroke leaves more gaps, a look-ahead away from 0.08 m wobbles more, and a pen
    one step too high skips. n makes the small scatter repeatable."""
    v = float(settings.get("v_draw", DRAW_SPEED))
    look = float(settings.get("lookahead_m", 0.08))
    depth = int(settings.get("pen_depth_steps") or 62)
    scatter = ((n * 37) % 11 - 5) * 0.002
    fill = 0.97 - 2.0 * max(0.0, v - 0.04) - (0.25 if depth <= 61 else 0.0) + scatter
    return {"ink_fill": round(max(0.0, min(1.0, fill)), 3), "ink_fill_min": round(max(0.0, fill - 0.1), 3),
            "coverage": 1.0, "watched_m": 0.25,
            "waviness_rms_mm": round(0.15 + 5.0 * abs(look - 0.08), 3),
            "width_mm_mean": 1.7 + 0.1 * (depth - 62), "width_mm_std": 0.03 + 0.02 * max(0, depth - 62),
            "darkness_mean": round(0.15 + 0.01 * (depth - 62), 3), "made_up": True}


class StubNav:
    def __init__(self, io=None):
        self.io = io
        self.plan: dict | None = None
        self.stopped = False
        self.executed: list[str] = []
        self.results: dict[str, list[dict]] = {}     # tests: scripted results per line
        self.draw_settings: dict | None = None       # what the line tuner asked for, if anything
        self.simulate_scores = True                  # False: summaries without the camera scores

    def plan_job(self, mission: dict, done: list[str], aborted: dict[str, float],
                 extra_obstacles: list[dict], start_pose: dict | None = None) -> dict:
        obstacles = list(mission.get("obstacles", [])) + list(extra_obstacles)
        (xmin, ymin), (xmax, ymax) = mission["bounds"]
        pen_x = -pen_tip_offset()[0]          # pen is this far behind the axle
        pos = ((start_pose["x"], start_pose["y"]) if start_pose
               else (mission["dock"]["x"], mission["dock"]["y"]))

        candidates, unplannable = [], []
        for line in mission["lines"]:
            if line["id"] in done:
                continue
            pts = line["points"]
            reason = None
            if any(not (xmin <= x <= xmax and ymin <= y <= ymax) for x, y in pts):
                reason = "line leaves the drawing bounds"
            for seg in zip(pts, pts[1:]):
                hit = _blocked(seg, obstacles)
                if hit and not reason:
                    reason = f"line passes too close to {hit}"
            if any(point_in_polygon(p, o["polygon"]) for p in pts for o in obstacles) and not reason:
                reason = "line is inside an obstacle"
            if reason:
                unplannable.append({"id": line["id"], "reason": reason})
                continue
            ux, uy = _unit(pts[0], pts[1])
            resume = float(aborted.get(line["id"], 0.0))
            pen_down = (pts[0][0] + ux * resume, pts[0][1] + uy * resume) if resume else tuple(pts[0])
            axle_down = (pen_down[0] + ux * pen_x, pen_down[1] + uy * pen_x)
            approach = (axle_down[0] - ux * APPROACH_M, axle_down[1] - uy * APPROACH_M)
            ex, ey = _unit(pts[-2], pts[-1])
            axle_end = (pts[-1][0] + ex * pen_x, pts[-1][1] + ey * pen_x)
            candidates.append({
                "id": line["id"], "start": pts[0], "end": pts[-1],
                "length_m": round(polyline_length(pts), 3),
                "draw_m": round(polyline_length(pts) - resume, 3),
                "resume_from_m": resume,
                "approach": [round(approach[0], 3), round(approach[1], 3)],
                "heading_deg": round(math.degrees(math.atan2(uy, ux)), 1),
                "pen_down": [round(pen_down[0], 3), round(pen_down[1], 3)],
                "pen_up": list(pts[-1]), "_axle_end": axle_end, "turns": len(pts) - 2,
            })

        order, lines, transits = [], [], []
        while candidates:
            candidates.sort(key=lambda c: math.dist(pos, c["approach"]))
            pick = None
            for c in candidates:
                ax, ay = c["approach"]
                inside = xmin <= ax <= xmax and ymin <= ay <= ymax
                if inside and not _blocked((pos, c["approach"]), obstacles):
                    pick = c
                    break
            if pick is None:
                for c in candidates:
                    unplannable.append({"id": c["id"], "reason": "no straight transit clear of "
                                        "obstacles (the stub planner has no detours)"})
                break
            candidates.remove(pick)
            transits.append({"to_line": pick["id"], "from": [round(pos[0], 3), round(pos[1], 3)],
                             "to": pick["approach"],
                             "length_m": round(math.dist(pos, pick["approach"]), 3),
                             "path": [[round(pos[0], 3), round(pos[1], 3)], pick["approach"]]})
            pos = pick.pop("_axle_end")
            order.append(pick["id"])
            lines.append(pick)

        draw = sum(ln["draw_m"] + APPROACH_M for ln in lines)
        transit = sum(t["length_m"] for t in transits)
        turns = 2 * len(lines) + sum(ln["turns"] for ln in lines)
        est = draw / DRAW_SPEED + transit / TRANSIT_SPEED + turns * TURN_TIME_S + len(lines) * 2 * PEN_MOVE_S
        self.plan = {"order": order, "lines": lines, "transits": transits,
                     "unplannable": unplannable, "total_draw_m": round(sum(l["draw_m"] for l in lines), 3),
                     "total_transit_m": round(transit, 3), "est_time_s": round(est, 1),
                     "planner": "stub_nav"}
        self.stopped = False
        return self.plan

    def execute_line(self, line_id: str) -> dict:
        self.stopped = False
        if self.plan is None or line_id not in self.plan["order"]:
            return {"line_id": line_id, "status": "aborted", "progress_m": 0.0,
                    "reason": "line is not in the current plan"}
        self.executed.append(line_id)
        line = next(l for l in self.plan["lines"] if l["id"] == line_id)
        if self.results.get(line_id):
            return self.results[line_id].pop(0)
        obj = self.io.on_line_start(line_id) if self.io is not None else None
        if obj is not None:
            # the executor stops by itself when the detector reports an object
            progress = round(line["resume_from_m"] + 0.4 * line["draw_m"], 3)
            return {"line_id": line_id, "status": "stopped", "progress_m": progress,
                    "reason": "unexpected object ahead"}
        if self.io is not None:
            (sx, sy), (ex, ey) = line["start"], line["end"]
            self.io.x, self.io.y = ex, ey
            self.io.heading_deg = math.degrees(math.atan2(ey - sy, ex - sx))
            self.io.line_checks = [{"present": True, "offset_mm": 0.8, "angle_deg": 0.1},
                                   {"present": True, "offset_mm": -1.1, "angle_deg": -0.2},
                                   {"present": True, "offset_mm": 0.4, "angle_deg": 0.0}]
            # what W4's line_check_node publishes on /line_check/summary at pen-up
            summary = {"frames": 3, "present_fraction": 1.0, "max_missing_m": 0.0, "source": "stub"}
            if self.draw_settings is not None and self.simulate_scores:
                summary.update(made_up_scores(self.draw_settings, len(self.executed)))
            self.io.summary = (summary, self.io.clock())
        return {"line_id": line_id, "status": "done", "progress_m": line["length_m"],
                "reason": "", "end_error_m": 0.004, "lateral_rms_mm": 1.1,
                "lateral_max_mm": 2.3, "heading_error_deg": 0.2, "source": "stub_nav"}

    def apply_draw_settings(self, settings: dict) -> dict:
        self.draw_settings = dict(settings)
        return dict(settings)

    def stop(self) -> None:
        self.stopped = True

    def go_to(self, x: float, y: float, clear_stop: bool = True) -> dict:
        if self.io is not None:
            self.io.x, self.io.y = x, y
        return {"status": "done", "reason": "", "pose": {"x": x, "y": y}}
