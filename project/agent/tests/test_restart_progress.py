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
