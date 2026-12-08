"""The agent on W3's real planner and executor (navigation/), through nav_adapter.W3Backend.

Claude-written (2026-11-21). No ROS: SimNavigator has the same methods as
navigation.api.Navigator but runs W3's MotionExecutor on W3's 2D simulator
(navigation.sim2d), the way W3's own tests do. The mission is W1's
maps/paper_test/mission.json. Checks the plan conversion, the per-line approval
in front of a real executor, the accuracy fields in the job log, plan-around
(PL-6) and the stop latch.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

from conftest import Harness
from job_runner import Settings
from mission import REPO_ROOT, load_mission
from nav_adapter import NavAdapter, W3Backend, convert_w3_result

sys.path.insert(0, str(REPO_ROOT / "project"))
nav_pkg = pytest.importorskip("navigation.sim2d")      # W3's code must be in this checkout

from navigation.executor import MotionExecutor  # noqa: E402
from navigation.geometry import segments_array  # noqa: E402
from navigation.localizer import GlobalLocalizer  # noqa: E402
from navigation.mission import load_mission as w3_load_mission  # noqa: E402
from navigation.planner import Planner, plan_summary_text  # noqa: E402
from navigation.robot import load_geometry  # noqa: E402
from navigation.sim2d import Sim2D, SimIO, SimParams  # noqa: E402

PAPER = REPO_ROOT / "maps" / "paper_test" / "mission.json"
W3_GEOMETRY = REPO_ROOT / "project" / "navigation" / "tests" / "fixtures" / "cad_offsets_w2.yaml"


class SimNavigator:
    """navigation.api.Navigator's methods on W3's simulator instead of ROS."""

    def __init__(self, path: Path):
        self.mission = w3_load_mission(path)
        self.robot = load_geometry(W3_GEOMETRY)
        d = self.mission.dock
        sim = Sim2D(self.mission, self.robot, SimParams(range_sigma=0.01, map_error_m=0.003,
                                                        map_error_deg=0.3, time_increment=0.1 / 720,
                                                        seed=1),
                    start=(d[0] + 0.02, d[1] - 0.015, d[2] + math.radians(2.0)))
        self.io = SimIO(sim, GlobalLocalizer(segments_array(self.mission.map_segments())))
        assert self.io.initialize().ok
        self.extra: list[dict] = []
        self.executor = MotionExecutor(self.io, Planner(self.mission, self.robot))
        self.stops: list[str] = []
        self.cleared = 0

    def plan_job(self) -> dict:
        plan = self.executor.planner.plan(start=self.io.pose(), done=sorted(self.executor.done),
                                          partial=self.executor.partial)
        plan["text"] = plan_summary_text(plan)
        return plan

    def add_obstacles(self, items):
        known = {o.get("id") for o in self.extra}
        self.extra += [it for it in items if it.get("id") not in known]
        self.executor.planner = Planner(self.mission, self.robot, extra=self.extra)

    def restore(self, done=None, partial=None):
        self.executor.done = set(done or [])
        self.executor.partial = dict(partial or {})

    def execute_line(self, line_id):
        return self.executor.execute_line(line_id)

    def go_to(self, x, y):                  # as in navigation.api.Navigator
        self.drives = getattr(self, "drives", 0) + 1
        d = self.mission.dock
        return self.executor.go_to((x, y), d[2] if math.hypot(x - d[0], y - d[1]) <= 0.02 else None)

    def stop(self, reason="agent"):
        self.stops.append(reason)
        self.executor.stop()

    def clear_stop(self):
        self.cleared += 1


@pytest.fixture
def w3(tmp_path):
    if not PAPER.exists():
        pytest.skip("W1's paper_test plan is not in this checkout")
    simnav = SimNavigator(PAPER)
    backend = W3Backend(simnav)

    def make(answers=()):
        h = Harness(tmp_path, answers, mission=load_mission(PAPER), nav_backend=backend,
                    settings=Settings(poll_s=0.01))
        h.nav = NavAdapter(backend, "navigation.api (sim2d)")
        h.runner.nav = h.nav
        return h, simnav
    return make


def test_w3_plan_converts_and_passes_the_bounds_check(w3):
    h, simnav = w3()
    plan = h.runner.make_plan()
    assert plan["order"], plan["unplannable"]
    assert plan["planner"] == "navigation.api" and "planner_text" in plan
    for ln in plan["lines"]:
        assert h.mission.inside(*ln["approach"]) and h.mission.inside(*ln["pen_down"])
        assert ln["length_m"] == pytest.approx(h.mission.lines[ln["id"]]["length_m"], abs=1e-3)
    assert {t["to_line"] for t in plan["transits"]} <= set(plan["order"])
    assert plan["est_time_s"] > 0
    text = h.runner.plan_summary()
    assert all(lid in text for lid in plan["order"])


def test_w3_executor_draws_only_after_yes_and_results_reach_the_log(w3):
    h, simnav = w3(["n", "abort"])
    h.runner.run_job()
    assert simnav.executor.done == set() and h.log.ids_in("Done") == []   # "n": nothing moved
    first = h.runner.plan["order"][0]
    h2, _ = w3(["y"])
    h2.runner.run_job([first])
    rec = h2.log.latest()[first]
    assert rec["outcome"] == "Done", rec
    ex = rec["accuracy"]["executor"]
    assert ex["lateral_rms_mm"] < 5.0 and ex["end_error_m"] < 0.03
    assert simnav.cleared >= 1                      # stop latch cleared only for the approved line


def test_w3_plan_around_changes_the_plan(w3):
    h, simnav = w3()
    before = h.runner.make_plan()
    lid = before["order"][0]
    line = h.mission.lines[lid]["points"]
    mid = ((line[0][0] + line[-1][0]) / 2, (line[0][1] + line[-1][1]) / 2)
    from mission import square_polygon
    h.runner.extra_obstacles.append({"id": "unexpected:X", "source": "unexpected",
                                     "polygon": square_polygon(mid[0], mid[1], 0.2)})
    after = h.runner.make_plan()
    assert simnav.extra and simnav.extra[0]["id"] == "unexpected:X"
    assert any(u["id"] == lid for u in after["unplannable"])
    assert "no longer plannable" in h.runner.plan_diff(before, after)


def test_w3_stop_goes_to_the_navigator(w3):
    h, simnav = w3()
    h.runner.stop("test")
    assert simnav.stops == ["agent"] and h.io.stop_calls == 1


def test_w3_result_conversion():
    r = convert_w3_result({"line_id": "L1", "status": "refused", "reason": "no /safety/stop yet"})
    assert r["status"] == "aborted" and "refused" in r["reason"] and r["progress_m"] == 0.0
    r = convert_w3_result({"status": "aborted", "abort_code": "safety_stop", "drawn_m": 0.3,
                           "progress_m": 0.3, "drawn_intervals": [[0, 0.3]]})
    assert r["status"] == "stopped" and r["progress_m"] == 0.3
    r = convert_w3_result({"status": "done", "rms_lateral_error_mm": 1.2, "max_lateral_error_mm": 3.0,
                           "end_error_mm": {"along": 3.0, "lateral": 4.0}, "progress_m": 0.85})
    assert r["lateral_rms_mm"] == 1.2 and r["end_error_m"] == 0.005


def test_a_line_drawn_from_its_far_end_reports_what_was_drawn():
    """Live trace 2026-11-21: 'L2 done (0.00 m)'. W3's progress_m is the pen's position along
    the line (0 at the first point); the agent reports the drawn length (W8)."""
    r = convert_w3_result({"status": "done", "drawn_m": 0.58, "progress_m": 0.0,
                           "drawn_intervals": [[0.0, 0.58]]})
    assert r["progress_m"] == 0.58 and r["position_m"] == 0.0
    r = convert_w3_result({"status": "aborted", "drawn_m": 0.2, "progress_m": 0.18,
                           "drawn_intervals": [[0.18, 0.58], [0.0, 0.1]]})       # resumed, overlap-free
    assert r["progress_m"] == 0.5
    r = convert_w3_result({"status": "aborted", "drawn_m": 0.2, "progress_m": 0.3,
                           "drawn_intervals": [[0.0, 0.3], [0.25, 0.4]]})       # overlap counted once
    assert r["progress_m"] == 0.4


def test_a_clean_job_really_drives_back_to_the_dock(w3):
    """The whole way through W3's executor in the 2D simulator: the line leaves the car away
    from the dock, and the drive brings it back. (The first version of this check passed
    without any drive: the stub pose it looked at never leaves the dock.)"""
    h, simnav = w3(["y"])
    d = simnav.mission.dock
    before = []

    def live_pose():
        x, y, th = simnav.io.pose()
        return {"x": x, "y": y, "heading_deg": math.degrees(th), "std_m": 0.005, "age_s": 0.0}
    h.io.pose = live_pose
    real = simnav.go_to

    def go_to(x, y):
        before.append(math.dist(simnav.io.pose()[:2], d[:2]))
        return real(x, y)
    simnav.go_to = go_to
    h.runner.s.return_to_dock = True
    cleared = simnav.cleared
    report = h.runner.run_job([h.runner.make_plan()["order"][0]])
    assert report["return_to_dock"]["status"] == "done", report["return_to_dock"]
    assert simnav.drives == 1 and before[0] > 0.20          # it really was away
    x, y, th = simnav.io.pose()
    assert math.dist((x, y), d[:2]) < 0.03
    assert abs(math.degrees(math.atan2(math.sin(th - d[2]), math.cos(th - d[2])))) < 5.0
    assert simnav.cleared == cleared + 1                    # for the line's yes, not for the drive
