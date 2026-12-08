"""Thin adapter between the agent and W3's planner and line executor.

Claude-written (2026-11-20; W3 backend 2026-11-21). The job runner only calls
the NavAdapter methods below. Two backends:

  w3    navigation.api.Navigator (project/navigation/, W3), in this process. The
        agent uses W3's Python API only, never the /nav/execute_line node.
  stub  stub_nav.StubNav, for tests and recorded traces without ROS.

W3Backend maps the agent's calls onto Navigator:
    plan_job(mission, done, aborted, extra, start_pose)
        -> nav.restore(done, partial)   partial = W3's own drawn intervals, else
                                        [[0, progress_m]] from the job log (restart)
           nav.add_obstacles(extra)     the operator's "plan around" objects (PL-6)
           nav.plan_job()               format "w3-job-plan/1", converted below
    execute_line(line_id)
        -> nav.clear_stop()             only here: the runner calls this after a recorded yes
           nav.execute_line(line_id)    blocks; done / aborted / refused
    stop()  -> nav.stop("agent")        latched until the next approved line

The agent's plan dict (PLAN_KEYS), which the runner, the summary, the bounds
check (SF-7) and the job log use:
    order        line ids in drawing order
    lines        [{"id", "start", "end", "length_m", "draw_m", "resume_from_m",
                   "approach": [x, y], "heading_deg", "pen_down": [x, y], "pen_up": [x, y]}]
    transits     [{"to_line", "from": [x, y], "to": [x, y], "length_m", "path": [[x, y], ...]}]
    unplannable  [{"id", "reason"}]
    total_draw_m, total_transit_m, est_time_s
An execute_line result: {"line_id", "status": "done" | "aborted" | "stopped",
"progress_m", "reason", and when known "end_error_m", "lateral_rms_mm",
"lateral_max_mm", "drawn_intervals", "abort_code"}.
"""
from __future__ import annotations

import importlib
import inspect
import math
import os
import sys
from pathlib import Path

PLAN_KEYS = ("order", "lines", "transits", "unplannable", "total_draw_m",
             "total_transit_m", "est_time_s")
RESULT_STATUSES = ("done", "aborted", "stopped")
W3_MODULE = "navigation.api"


class NavUnavailable(RuntimeError):
    pass


class NavAdapter:
    def __init__(self, backend, name: str):
        self.backend = backend
        self.name = name

    def plan_job(self, mission: dict, done: list[str], aborted: dict[str, float],
                 extra_obstacles: list[dict], start_pose: dict | None = None,
                 drawn_intervals: dict | None = None) -> dict:
        fn = self.backend.plan_job
        kwargs = {}
        params = inspect.signature(fn).parameters
        if "start_pose" in params:
            kwargs["start_pose"] = start_pose
        if "drawn_intervals" in params:
            kwargs["drawn_intervals"] = drawn_intervals or {}
        plan = fn(mission, list(done), dict(aborted), list(extra_obstacles), **kwargs)
        missing = [k for k in PLAN_KEYS if k not in plan]
        if missing:
            raise NavUnavailable(f"{self.name}.plan_job returned a plan without {missing}")
        return plan

    def execute_line(self, line_id: str) -> dict:
        result = dict(self.backend.execute_line(line_id))
        result.setdefault("line_id", line_id)
        result.setdefault("progress_m", 0.0)
        result.setdefault("reason", "")
        if result.get("status") not in RESULT_STATUSES:
            result["reason"] = f"executor returned status {result.get('status')!r}; {result['reason']}"
            result["status"] = "aborted"
        return result

    def stop(self) -> None:
        self.backend.stop()

    def drawn_intervals(self, line_id: str) -> list | None:
        """What is drawn of a line so far, while it runs; None if the backend cannot tell."""
        fn = getattr(self.backend, "drawn_intervals", None)
        return fn(line_id) if fn else None

    def preview(self, line_id: str | None = None, goal: tuple | None = None) -> str | None:
        """Have the object detector check this route before its reports are read. No motion."""
        fn = getattr(self.backend, "preview", None)
        return fn(line_id, goal) if fn else None

    def apply_draw_settings(self, settings: dict) -> dict | None:
        """Drawing settings for the next lines (line tuner). Returns what is now in force, or
        None when this backend has no such settings (the stub)."""
        fn = getattr(self.backend, "apply_draw_settings", None)
        return fn(dict(settings)) if fn else None

    def can_go_to(self) -> bool:
        return hasattr(self.backend, "go_to")

    def go_to(self, x: float, y: float, clear_stop: bool = True) -> dict:
        """clear_stop only after a recorded yes: without one, a stop stays in force."""
        if not self.can_go_to():
            return {"status": "aborted", "reason": f"{self.name} has no go_to()"}
        return dict(self.backend.go_to(x, y) if clear_stop
                    else self.backend.go_to(x, y, clear_stop=False))


def _pt(p) -> list[float]:
    return [round(float(p[0]), 4), round(float(p[1]), 4)]


def convert_w3_plan(plan: dict, mission: dict) -> dict:
    """W3's "w3-job-plan/1" plan -> the agent's plan dict (see the module docstring)."""
    lines_by_id = {ln["id"]: ln for ln in mission["lines"]}
    lines, transits = [], []
    for job in plan["jobs"]:
        lid = job["line_id"]
        strokes = job["strokes"]
        first, last = strokes[0], strokes[-1]
        pts = lines_by_id[lid]["points"]
        lines.append({
            "id": lid, "start": _pt(pts[0]), "end": _pt(pts[-1]),
            "length_m": round(float(job["length_m"]), 3),
            "draw_m": round(sum(st["draw"]["length_m"] for st in strokes), 3),
            "resume_from_m": round(float(first["from_m"]), 3) if job["direction"] == "forward"
            and first["from_m"] > 0 else 0.0,
            "direction": job["direction"], "strokes": len(strokes),
            "approach": _pt(first["approach"]["base_start"]),
            "heading_deg": first["heading_deg"],
            "pen_down": _pt(first["pen_down"]["pen_at"]),
            "pen_up": _pt(last["pen_up"]["pen_at"]),
        })
        path = [_pt(p) for st in strokes for p in st["transit"]["path"]]
        if path:
            transits.append({"to_line": lid, "from": path[0], "to": path[-1], "path": path,
                             "length_m": round(sum(st["transit"]["length_m"] for st in strokes), 3)})
    summary = plan.get("summary", {})
    return {"order": list(plan["order"]), "lines": lines, "transits": transits,
            "unplannable": [{"id": u["line_id"], "reason": u["reason"]} for u in plan["unplannable"]],
            "total_draw_m": round(float(summary.get("draw_m", 0.0)), 3),
            "total_transit_m": round(float(summary.get("transit_m", 0.0)), 3),
            "est_time_s": round(float(summary.get("est_time_s", 0.0)), 1),
            "planner": "navigation.api", "planner_text": plan.get("text", "")}


def union_length(intervals) -> float:
    """Length covered by intervals [[a, b], ...] along a line, overlaps counted once."""
    total, end = 0.0, None
    for a, b in sorted((min(a, b), max(a, b)) for a, b in intervals):
        if end is None or a > end:
            total += b - a
            end = b
        elif b > end:
            total += b - end
            end = b
    return round(total, 4)


def convert_w3_result(r: dict) -> dict:
    """W3's execute_line result -> the agent's result (keeps W3's fields too)."""
    out = dict(r)
    status = r.get("status")
    if status == "refused":
        out["status"] = "aborted"
        out["reason"] = f"executor refused: {r.get('reason', '')}"
    elif status == "aborted" and r.get("abort_code") == "safety_stop":
        out["status"] = "stopped"
    # W3's progress_m is where along the line (from its first point) the pen stopped: 0.0 for
    # a line drawn in full from its far end, so the terminal said "L2 done (0.00 m)". The
    # agent's progress_m is how much of the line is drawn: the union of the drawn intervals
    # (W8, 2026-11-21). W3's value is kept as position_m.
    out["position_m"] = float(r.get("progress_m", r.get("drawn_m", 0.0)) or 0.0)
    intervals = r.get("drawn_intervals") or []
    out["progress_m"] = (union_length(intervals) if intervals
                         else float(r.get("drawn_m", r.get("progress_m", 0.0)) or 0.0))
    if r.get("rms_lateral_error_mm") is not None:
        out["lateral_rms_mm"] = r["rms_lateral_error_mm"]
    if r.get("max_lateral_error_mm") is not None:
        out["lateral_max_mm"] = r["max_lateral_error_mm"]
    end = r.get("end_error_mm")
    if isinstance(end, dict) and end.get("along") is not None:
        out["end_error_m"] = round(math.hypot(end["along"], end.get("lateral") or 0.0) / 1000, 4)
    return out


class W3Backend:
    """navigation.api.Navigator behind the agent's three calls."""

    def __init__(self, navigator):
        self.nav = navigator

    def plan_job(self, mission: dict, done: list[str], aborted: dict[str, float],
                 extra_obstacles: list[dict], start_pose: dict | None = None,
                 drawn_intervals: dict | None = None) -> dict:
        own = getattr(self.nav.executor, "partial", {}) or {}
        logged = drawn_intervals or {}
        # After a restart the executor has no intervals of its own: use the job log's (a line
        # drawn in reverse is not [0, m]). W7 integration, 2026-11-21.
        partial = {lid: own.get(lid) or logged.get(lid) or [[0.0, float(m)]] for lid, m in aborted.items()}
        self.nav.restore(done=list(done), partial=partial)
        if extra_obstacles:
            # W3 takes the /objects/unexpected format and keeps the footprint 0.20 m away
            self.nav.add_obstacles([{k: o[k] for k in ("id", "x", "y", "size_m")} if "x" in o
                                    else {"id": o["id"], "polygon": o["polygon"]}
                                    for o in extra_obstacles])
        return convert_w3_plan(self.nav.plan_job(), mission)

    def execute_line(self, line_id: str) -> dict:
        self.nav.clear_stop()           # the runner only gets here after a recorded yes
        return convert_w3_result(self.nav.execute_line(line_id))

    def stop(self) -> None:
        self.nav.stop("agent")

    def go_to(self, x: float, y: float, clear_stop: bool = True) -> dict:
        if clear_stop:                  # only after a recorded yes; the dock drive at the end
            self.nav.clear_stop()       # of a clean job has none and keeps any stop in force
        return self.nav.go_to(x, y)

    def preview(self, line_id: str | None = None, goal: tuple | None = None) -> str | None:
        fn = getattr(self.nav, "preview", None)
        return fn(line_id, goal) if fn else None

    def drawn_intervals(self, line_id: str) -> list:
        return self.nav.executor.drawn_intervals(line_id)

    def apply_draw_settings(self, settings: dict) -> dict:
        return self.nav.set_draw_settings(**settings)


def load_nav(backend: str | None = None, io=None, mission_path=None) -> NavAdapter:
    """backend 'w3' (W3's Navigator) or 'stub' (stub_nav, needs a StubRobotIO).
    Default from NAV_BACKEND, else 'w3'. Never falls back to the stub by itself:
    a silent stub on the real car would log lines as Done that were never drawn."""
    backend = backend or os.environ.get("NAV_BACKEND", "w3")
    if backend == "stub":
        from stub_nav import StubNav
        return NavAdapter(StubNav(io), "stub_nav")
    project_dir = Path(__file__).resolve().parents[1]
    if str(project_dir) not in sys.path:
        sys.path.insert(0, str(project_dir))
    try:
        module = importlib.import_module(W3_MODULE)
    except ImportError as exc:
        raise NavUnavailable(f"cannot import {W3_MODULE} ({exc}); start with --stub to use "
                             "the stub planner") from exc
    return NavAdapter(W3Backend(module.Navigator(mission_path)), "navigation.api")
