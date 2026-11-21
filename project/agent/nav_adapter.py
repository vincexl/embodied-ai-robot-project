"""Thin adapter between the agent and W3's planner and line executor.

Claude-written (2026-11-20). The agent only ever calls the functions below. W3
builds project/navigation/ with a Python API; until it lands, the agent runs on
stub_nav.py. Keeping the calls in one file means only this file changes if W3's
names differ.

What the agent expects from W3, module project/navigation/agent_api.py
(importable as navigation.agent_api):

    plan_job(mission: dict, done: list[str], aborted: dict[str, float],
             extra_obstacles: list[dict], start_pose: dict | None = None) -> dict
        mission          mission.json as a dict (REQUIREMENTS 6.3)
        done             line ids not to plan (already drawn, or skipped in this job)
        aborted          {line_id: meters already drawn}; resume from there (PL-5)
        extra_obstacles  [{"id", "polygon": [[x, y], ...], "source": "unexpected"}] (PL-6)
        start_pose       {"x", "y", "heading_deg"} of the robot now (optional argument)
        returns the plan dict described in PLAN_KEYS below. Also publishes /job/plan.

    execute_line(line_id: str) -> dict
        Transit to the line's approach point, draw it (pen-down resent every 1 s),
        lift the pen, stop. Blocks until finished or stopped. Uses the last plan.
        returns {"line_id", "status": "done" | "aborted" | "stopped", "progress_m",
                 "reason", and accuracy fields when known: "end_error_m",
                 "lateral_rms_mm", "lateral_max_mm", "heading_error_deg"}

    stop() -> None
        Stop at once from any thread: wheels stop, pen up, execute_line returns "stopped".

    go_to(x: float, y: float) -> dict           (optional)
        Pen-up transit to a point, footprint kept clear of obstacles.

Plan dict (PLAN_KEYS):
    order        line ids in drawing order
    lines        [{"id", "start", "end", "length_m", "draw_m", "resume_from_m",
                   "approach": [x, y], "heading_deg", "pen_down": [x, y], "pen_up": [x, y]}]
    transits     [{"to_line", "from": [x, y], "to": [x, y], "length_m", "path": [[x, y], ...]}]
    unplannable  [{"id", "reason"}]
    total_draw_m, total_transit_m, est_time_s
"""
from __future__ import annotations

import importlib
import inspect
import os
import sys
from pathlib import Path

PLAN_KEYS = ("order", "lines", "transits", "unplannable", "total_draw_m",
             "total_transit_m", "est_time_s")
RESULT_STATUSES = ("done", "aborted", "stopped")
W3_MODULE = "navigation.agent_api"


class NavUnavailable(RuntimeError):
    pass


class NavAdapter:
    def __init__(self, backend, name: str):
        self.backend = backend
        self.name = name

    def plan_job(self, mission: dict, done: list[str], aborted: dict[str, float],
                 extra_obstacles: list[dict], start_pose: dict | None = None) -> dict:
        fn = self.backend.plan_job
        kwargs = {}
        if "start_pose" in inspect.signature(fn).parameters:
            kwargs["start_pose"] = start_pose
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

    def can_go_to(self) -> bool:
        return hasattr(self.backend, "go_to")

    def go_to(self, x: float, y: float) -> dict:
        if not self.can_go_to():
            return {"status": "aborted", "reason": f"{self.name} has no go_to()"}
        return dict(self.backend.go_to(x, y))


def load_nav(backend: str | None = None, io=None) -> NavAdapter:
    """backend 'w3' (W3's module) or 'stub' (stub_nav, needs a StubRobotIO).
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
    return NavAdapter(module, W3_MODULE)
