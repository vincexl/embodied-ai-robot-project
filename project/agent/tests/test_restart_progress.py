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
