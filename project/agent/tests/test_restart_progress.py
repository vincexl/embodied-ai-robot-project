"""A line cut off by a killed agent resumes from what was really drawn (AG-5, PL-5).

Claude-written (2026-11-21, W7 integration). Live S6 showed the restarted agent planning
the interrupted line from 0 m: the log had only its Running record (progress 0).
"""
from types import SimpleNamespace

from nav_adapter import W3Backend


def test_progress_records_give_the_resume_point_after_a_restart(harness):
    h = harness(["y", "r"])
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.log.set_state("L1", "Running")
    h.log.record_progress("L1", [[0.0, 0.2]])
    h.log.record_progress("L1", [[0.0, 0.42]])           # the process died here
    h.make_runner().resolve_running_lines()
    rec = h.log.latest()["L1"]
    assert rec["outcome"] == "Aborted" and rec["progress_m"] == 0.42
    assert h.log.drawn_intervals() == {"L1": [[0.0, 0.42]]}
    assert h.log.resume_points() == {"L1": 0.42}


def test_done_line_has_no_drawn_intervals(harness):
    h = harness(["y"])
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.log.set_state("L1", "Running")
    h.log.record_progress("L1", [[0.0, 0.3]])
    h.log.set_state("L1", "Done", progress_m=1.0)
    assert h.log.drawn_intervals() == {}


def test_w3_backend_resumes_a_reverse_line_from_the_logged_interval():
    got = {}
    nav = SimpleNamespace(executor=SimpleNamespace(partial={}),
                          restore=lambda done, partial: got.update(partial=partial),
                          add_obstacles=lambda items: None,
                          plan_job=lambda: {"jobs": [], "order": [], "unplannable": [], "summary": {}})
    backend = W3Backend(nav)
    try:
        backend.plan_job({"lines": []}, [], {"L2": 0.4}, [], drawn_intervals={"L2": [[0.18, 0.58]]})
    except Exception:
        pass                                             # plan conversion is not under test
    assert got["partial"] == {"L2": [[0.18, 0.58]]}


class RefusingBackend:
    """Plans like the stub; the executor refuses to start (nothing drawn), as W3 does."""

    def __init__(self, io):
        from stub_nav import StubNav
        self.stub = StubNav(io)

    def plan_job(self, mission, done, aborted, extra, start_pose=None):
        return self.stub.plan_job(mission, done, aborted, extra, start_pose)

    def execute_line(self, line_id):
        return {"line_id": line_id, "status": "aborted", "progress_m": 0.0, "drawn_m": 0.0,
                "drawn_intervals": [[0.0, 0.3]], "reason": "executor refused: localization state is 'stale'"}

    def stop(self):
        pass


def test_a_refused_attempt_keeps_the_resume_point(harness):
    """Live S5: a retry refused by the executor logged progress 0 and the line was redrawn."""
    h = harness(["y", "y"])
    h.nav.backend = RefusingBackend(h.io)
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.log.set_state("L1", "Running")
    h.log.set_state("L1", "Aborted", progress_m=0.3, drawn_intervals=[[0.0, 0.3]])
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.runner.execute_line("L1")
    rec = h.log.latest()["L1"]
    assert rec["outcome"] == "Aborted" and rec["progress_m"] == 0.3
    assert h.log.resume_points() == {"L1": 0.3} and h.log.drawn_intervals() == {"L1": [[0.0, 0.3]]}


def test_localizer_rejections_during_a_line_go_to_the_job_log(harness):
    """LC-3: a rejected lidar update is logged (W7, from live S5)."""
    h = harness(["y"])
    h.io.take_rejections = lambda: [{"event": "rejected", "t": 1.0, "dx": 0.5, "dy": 0.0,
                                     "reason": "jump 0.50 m > 0.15 m"}] if not h.log.events("update_rejected") else []
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.runner.execute_line("L1")
    rec = h.log.events("update_rejected")
    assert len(rec) == 1 and rec[0]["line_id"] == "L1" and rec[0]["dx"] == 0.5


# ── W8, 2026-11-21: resume from where the pen tip is, not only the last record ──
import pytest  # noqa: E402

import mission  # noqa: E402
from mission import project_on_polyline  # noqa: E402


def _put_tip(h, x_tip: float, y_tip: float, heading_deg: float = 0.0) -> None:
    """Place the stub robot so its pen tip is at (x_tip, y_tip) for a heading of 0 or 180."""
    ox, _ = mission.pen_tip_offset()          # the patched one in tests
    sign = 1.0 if heading_deg == 0.0 else -1.0
    h.io.x, h.io.y, h.io.heading_deg = x_tip - sign * ox, y_tip, heading_deg


def _cut_off(h, intervals):
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.log.set_state("L1", "Running")
    h.log.record_progress("L1", intervals)


def test_restart_resumes_from_the_pen_tip_when_it_coasted_past_the_record(harness):
    """Live S6: the robot coasted ~4 cm with the pen down after the kill."""
    h = harness(["y", "r"])
    _cut_off(h, [[0.0, 0.42]])
    _put_tip(h, 0.4 + 0.46, 0.401)                       # L1 runs from x = 0.4 along +x
    h.make_runner().resolve_running_lines()
    rec = h.log.latest()["L1"]
    assert rec["outcome"] == "Aborted" and abs(rec["progress_m"] - 0.46) < 2e-3
    assert h.log.drawn_intervals()["L1"] == [[0.0, pytest.approx(0.46, abs=2e-3)]]


def test_restart_keeps_the_record_when_it_is_further_than_the_pen_tip(harness):
    h = harness(["y", "r"])
    _cut_off(h, [[0.0, 0.42]])
    _put_tip(h, 0.4 + 0.30, 0.40)                        # tip behind the record: keep 0.42
    h.make_runner().resolve_running_lines()
    assert h.log.drawn_intervals()["L1"] == [[0.0, 0.42]]


def test_restart_extends_a_reverse_stroke_toward_the_start(harness):
    """W3 may draw a line from its far end; the interval then grows downward."""
    h = harness(["y", "r"])
    _cut_off(h, [[0.58, 1.0]])
    _put_tip(h, 0.4 + 0.54, 0.40, heading_deg=180.0)
    h.make_runner().resolve_running_lines()
    assert h.log.drawn_intervals()["L1"] == [[pytest.approx(0.54, abs=2e-3), 1.0]]


def test_restart_ignores_a_pen_tip_off_the_line_or_far_from_the_drawn_part(harness):
    h = harness(["y", "r"])
    _cut_off(h, [[0.0, 0.42]])
    _put_tip(h, 0.4 + 0.46, 0.50)                        # 10 cm beside the line
    h.make_runner().resolve_running_lines()
    assert h.log.drawn_intervals()["L1"] == [[0.0, 0.42]]
    h2 = harness(["y", "r"])
    _cut_off(h2, [[0.0, 0.42]])
    _put_tip(h2, 0.4 + 0.80, 0.40)                       # 38 cm on: not this stroke's coast
    h2.make_runner().resolve_running_lines()
    assert h2.log.drawn_intervals()["L1"] == [[0.0, 0.42]]


def test_restart_clamps_the_pen_tip_to_the_line_end(harness):
    h = harness(["y", "r"])
    _cut_off(h, [[0.0, 0.97]])
    _put_tip(h, 0.4 + 1.01, 0.40)                        # 1 cm past the end point
    h.make_runner().resolve_running_lines()
    assert h.log.drawn_intervals()["L1"] == [[0.0, 1.0]]


def test_restart_without_a_pose_uses_the_logged_progress(harness):
    h = harness(["y", "r"])
    _cut_off(h, [[0.0, 0.42]])
    h.io.pose_stamp = None                               # localizer silent
    h.make_runner().resolve_running_lines()
    assert h.log.drawn_intervals()["L1"] == [[0.0, 0.42]]


def test_project_on_polyline_measures_along_every_segment():
    pts = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]
    s, lat = project_on_polyline(pts, (1.02, 0.5))
    assert abs(s - 1.5) < 1e-9 and abs(lat - 0.02) < 1e-9
    s, lat = project_on_polyline(pts, (-0.3, 0.0))
    assert s == 0.0 and abs(lat - 0.3) < 1e-9


def test_a_partly_drawn_line_planned_in_reverse_is_asked_as_resume(harness):
    """W7 note: a line drawn in reverse after an abort was asked as 'Draw L1 ...'."""
    h = harness(["y", "y"])
    _cut_off(h, [[0.0, 0.42]])
    h.log.set_state("L1", "Aborted", progress_m=0.42, drawn_intervals=[[0.0, 0.42]])
    h.runner.make_plan()
    ln = h.runner.plan_line("L1")
    ln["resume_from_m"], ln["direction"], ln["draw_m"] = 0.0, "reverse", 0.58   # as W3 plans it
    h.runner.ask_permission("L1")
    prompt = h.op.prompts[-1]
    assert prompt.startswith("Resume L1 (0.58 m left of 1.00 m, from the (1.40, 0.40) end back")
