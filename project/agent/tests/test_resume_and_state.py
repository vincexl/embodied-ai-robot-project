"""AG-5 resume after restart, PL-5 resume of an aborted line, AG-7 /job/state, and the
work-zone check on the live pose (G6). Claude-written (2026-11-20)."""
import car_tools
from conftest import OBJ


def test_restart_does_not_redraw_done_lines(harness):
    h = harness(["y", "abort"])
    h.runner.run_job()                                   # L1 done, then the operator aborts
    h.op.answers = ["y", "y", "y"]
    fresh = h.make_runner()                              # a new agent process, same job log
    fresh.run_job()
    assert h.stub.executed == ["L1", "L4", "L3", "L2"]
    assert "already done: L1" in h.text()


def test_running_line_at_startup_goes_to_the_operator(harness):
    h = harness(["y", "r", "y", "y", "y", "y"])
    h.io.scenario["L2"] = {"object": dict(OBJ)}
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.log.set_state("L1", "Running", progress_m=0.45)   # the process died here
    fresh = h.make_runner()
    fresh.resolve_running_lines()
    assert h.op.prompts[1].startswith("L1 was Running when the agent last stopped (last recorded 0.45 m drawn)")
    assert h.log.state("L1") == "Aborted"
    assert h.log.events("startup")[0]["decision"] == "resume"
    fresh.make_plan()
    assert fresh.plan_line("L1")["resume_from_m"] == 0.45
    assert fresh.plan_line("L1")["draw_m"] == 0.55


def test_startup_done_and_skip_answers(harness):
    h = harness(["y", "y", "d", "s"])
    h.runner.make_plan()
    for lid in ("L1", "L2"):
        h.runner.ask_permission(lid)
        h.log.set_state(lid, "Running")
    h.make_runner().resolve_running_lines()
    assert h.log.state("L1") == "Done" and h.log.state("L2") == "Skipped"


def test_running_line_is_never_planned_until_resolved(harness):
    h = harness(["y"])
    h.runner.make_plan()
    h.runner.ask_permission("L1")
    h.log.set_state("L1", "Running")
    fresh = h.make_runner()
    fresh.make_plan()
    assert "L1" not in fresh.plan["order"]
    assert "still Running" in fresh.line_refusal("L1")


def test_job_state_is_published_with_the_contract_fields(harness):
    h = harness(["y", "y", "y", "y", "a"])
    h.io.scenario["L2"] = {"object": dict(OBJ)}
    h.runner.run_job()
    states = h.io.published_states
    assert any(s["current_line"] == "L1" for s in states)
    last = states[-1]
    for key in ("plan", "state", "current_line", "pose", "last_object_event", "lines", "plan_sha256"):
        assert key in last
    assert {"id": "L1", "status": "Done"}.items() <= last["lines"][0].items() or \
        any(ln["id"] == "L1" and ln["status"] == "Done" for ln in last["lines"])
    assert last["state"] == "aborted"
    assert any(s["state"] == "running" for s in states)
    assert any(s["state"] == "waiting_for_operator" for s in states)
    assert last["plan"] == "paper_test_fixture"
    assert last["last_object_event"]["decision"] == "abort"
    assert last["states"]["L2"] == "Aborted" and last["states"]["L1"] == "Done"


def test_unplannable_line_shows_in_job_state(harness):
    h = harness()
    h.runner.extra_obstacles.append({"id": "X", "polygon": [[0.7, 0.6], [0.9, 0.6], [0.9, 0.8], [0.7, 0.8]]})
    h.runner.make_plan()
    assert h.runner.state_dict()["states"]["L2"] == "Unplannable"
    assert "not plannable: L2" in h.runner.plan_summary()


def test_done_line_records_accuracy_from_executor_and_camera(harness):
    h = harness(["y"])
    h.runner.run_job(["L1"])
    rec = h.log.latest()["L1"]
    assert rec["accuracy"]["executor"]["lateral_rms_mm"] == 1.1
    assert rec["accuracy"]["camera"]["frames"] == 3
    assert rec["accuracy"]["camera"]["present_fraction"] == 1.0
    assert rec["accuracy"]["line_check_summary"]["source"] == "stub"     # W4's /line_check/summary
    assert rec["progress_m"] == 1.0


def test_old_line_summary_is_not_taken_for_this_line(harness):
    h = harness(["y"])
    h.io.summary = ({"source": "an earlier line"}, h.clock() - 10.0)
    h.stub.results["L1"] = [{"line_id": "L1", "status": "done", "progress_m": 1.0}]
    h.runner.run_job(["L1"])
    assert h.log.latest()["L1"]["accuracy"]["line_check_summary"] is None


def test_work_zone_uses_the_live_pose(harness):
    h = harness()
    car_tools.configure(h.runner)
    before = car_tools.check_work_zone.invoke({})
    assert before["next_line"] == "L1" and before["inside_drawing"] is True
    h.runner.make_plan()
    h.io.x, h.io.y = h.runner.plan_line("L1")["approach"]
    after = car_tools.check_work_zone.invoke({})
    assert after["state"] == "arrived" and after["target_kind"] == "planned approach point"
    h.io.x = 2.5
    assert car_tools.check_work_zone.invoke({})["inside_drawing"] is False


def test_show_plan_reports_next_line(harness):
    h = harness(["y", "abort"])
    car_tools.configure(h.runner)
    assert "error" in car_tools.show_plan.invoke({})
    h.runner.run_job()
    out = car_tools.show_plan.invoke({})
    assert out["next_line"] == "L4" and "L1" not in out["remaining_in_plan"]


def test_camera_summary_uses_only_pen_down_frames():
    """Live trace 2026-11-21: L2-L4 read max 27 mm / mean 5 deg because frames from the
    transit and the turn after pen-up (pen up, other ink in view) were averaged in (W8)."""
    from job_runner import camera_summary
    frames = [{"present": True, "offset_mm": 0.3, "angle_deg": 0.1, "pen_state": 1},
              {"present": True, "offset_mm": -0.5, "angle_deg": -0.1, "pen_state": 1},
              {"present": False, "offset_mm": None, "angle_deg": None, "pen_state": 1},
              {"present": True, "offset_mm": 26.9, "angle_deg": 12.0, "pen_state": 0},
              {"present": True, "offset_mm": 20.0, "angle_deg": 8.0, "pen_state": 2}]
    s = camera_summary(frames)
    assert s["frames"] == 3 and s["max_abs_offset_mm"] == 0.5 and s["mean_angle_deg"] == 0.0
    assert camera_summary([{"present": True, "offset_mm": 1.0, "angle_deg": 0.0}])["frames"] == 1
    assert camera_summary(frames[3:])["frames"] == 0
