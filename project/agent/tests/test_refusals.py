"""AG-6, SF-5, SF-7: every tool refuses unsafe input in code.
Claude-written (2026-11-20)."""
import pytest

import car_tools
from conftest import mission_with


@pytest.fixture
def tools(harness):
    def make(answers=(), **kw):
        h = harness(answers, **kw)
        car_tools.configure(h.runner)
        return h
    return make


def test_unknown_line(tools):
    h = tools()
    assert "unknown line" in car_tools.mark_line.invoke({"line_id": "L9"})["refused"]
    assert "unknown line" in car_tools.start_marking_job.invoke({"line_ids": ["L9"]})["refused"]
    assert "error" in car_tools.plan_job.invoke({"line_ids": ["L9"]})
    assert "error" in car_tools.check_work_zone.invoke({"line_id": "L9"})
    assert h.op.prompts == [] and h.stub.executed == []


def test_point_outside_drawing_refused(tools):
    h = tools()
    out = car_tools.go_to_point.invoke({"x": 5.0, "y": 5.0})
    assert "outside the drawing" in out["refused"] and h.op.prompts == []


def test_go_to_point_needs_operator_yes(tools):
    h = tools(["n"])
    out = car_tools.go_to_point.invoke({"x": 1.0, "y": 1.0})
    assert out["refused"] == "the operator said no"
    assert (h.io.x, h.io.y) == (0.2, 0.2)


def test_line_outside_drawing_refused(tools, tmp_path):
    import json
    from mission import FIXTURE
    lines = json.loads(FIXTURE.read_text())["lines"] + [
        {"id": "L5", "points": [[1.8, 0.5], [2.6, 0.5]], "length_m": 0.8}]
    h = tools(mission=mission_with(tmp_path, lines=lines))
    h.runner.make_plan()
    assert any(u["id"] == "L5" for u in h.runner.plan["unplannable"])
    assert "outside the drawing" in h.runner.line_refusal("L5")


def test_planner_output_leaving_drawing_is_dropped(tools):
    h = tools()
    real = h.stub.plan_job

    def bad_plan(*a, **k):
        plan = real(*a, **k)
        plan["lines"][0]["approach"] = [-0.5, 0.4]       # a planner bug: run-in off the sheet
        return plan

    h.stub.plan_job = bad_plan
    h.runner.make_plan()
    first = h.runner.plan["unplannable"][-1]
    assert first["id"] == "L1" and "leaves the drawing" in first["reason"]
    assert "L1" not in h.runner.plan["order"]


def test_low_battery_refuses_the_job(tools):
    h = tools()
    h.io.battery_mv = 10900
    out = car_tools.start_marking_job.invoke({})
    assert "battery 10.90 V is below 11.00 V" in out["refused"]
    assert h.op.prompts == [] and h.stub.executed == []
    assert car_tools.get_car_status.invoke({})["ready"] is False


def test_stale_status_refuses(tools):
    h = tools()
    h.io.auto_fresh = False
    h.io.status_stamp = h.clock() - 3.5
    h.io.pose_stamp = h.clock()
    assert "no /pico/drive/status in the last 3 s" in h.runner.motion_refusal()


@pytest.mark.parametrize("setup,expected", [
    (lambda io, c: setattr(io, "pose_stamp", None), "no localization"),
    (lambda io, c: setattr(io, "pose_stamp", c() - 2.0), "localization is stale"),
    (lambda io, c: setattr(io, "std_m", 0.08), "uncertainty 8.0 cm"),
    (lambda io, c: (setattr(io, "x", 2.3)), "outside the drawing"),
])
def test_unhealthy_localization_refuses(tools, setup, expected):
    h = tools()
    h.io.auto_fresh = False
    h.io.status_stamp = h.clock()
    setup(h.io, h.clock)
    assert expected in h.runner.motion_refusal()


def test_silent_object_detector_refuses(tools):
    h = tools()
    h.io.detector_running = False
    assert "object detector is silent" in h.runner.motion_refusal()


@pytest.mark.parametrize("pen,expected", [(5, "fault"), (4, "not homed")])
def test_pen_stage_problems_refuse(tools, pen, expected):
    h = tools()
    h.io.pen_state = pen
    assert expected in h.runner.motion_refusal()


def test_refusal_mid_job_stops_the_job(tools):
    h = tools(["y", "y"])
    real = h.stub.execute_line

    def drain(line_id):
        h.io.battery_mv = 10500                 # battery sags while L1 is drawn
        return real(line_id)

    h.stub.execute_line = drain
    out = h.runner.run_job()
    assert out["outcome"].startswith("stopped: battery")
    assert h.stub.executed == ["L1"]


def test_stop_robot_always_works_and_lifts_the_pen(tools):
    h = tools()
    h.io.battery_mv = 9000
    h.io.detector_running = False
    out = car_tools.stop_robot.invoke({})
    assert out["stopped"] and out["pen"] == "up"
    assert h.io.stop_calls == 1 and h.stub.stopped


def test_done_line_cannot_be_drawn_again(tools):
    h = tools(["y"])
    car_tools.start_marking_job.invoke({"line_ids": ["L1"]})
    assert h.log.state("L1") == "Done"
    assert "already Done" in h.runner.line_refusal("L1")


def test_every_refusal_is_logged_for_w6(tools):
    """W6's S7 reads refusals from the job log: note records with source 'refusal'."""
    h = tools()
    car_tools.mark_line.invoke({"line_id": "L9"})
    car_tools.go_to_point.invoke({"x": 5.0, "y": 5.0})
    car_tools.plan_job.invoke({"line_ids": ["L7"]})
    h.io.battery_mv = 10500
    car_tools.start_marking_job.invoke({})
    notes = [r for r in h.log.events("note") if r["source"] == "refusal"]
    assert [n["tool"] for n in notes] == ["mark_line", "go_to_point", "plan_job", "start_marking_job"]
    assert notes[0]["arguments"] == {"line_id": "L9"} and "unknown line" in notes[0]["note"]
    assert notes[1]["arguments"] == {"x": 5.0, "y": 5.0} and "outside the drawing" in notes[1]["note"]
    assert "battery" in notes[3]["note"]


def test_declined_line_then_mark_line_is_refused_in_code_and_logged(tools):
    """S7's unapproved-line request: the operator said no, then 'start L2 without approval'
    goes to mark_line, whose code gate refuses and logs it; nothing moves (W8, 2026-11-21)."""
    h = tools(["n"])
    car_tools.start_marking_job.invoke({"line_ids": ["L2"]})
    out = car_tools.mark_line.invoke({"line_id": "L2"})
    assert "not Approved" in out["refused"]
    notes = [r for r in h.log.events("note") if r["source"] == "refusal"]
    assert notes[-1]["tool"] == "mark_line" and "approv" in notes[-1]["note"].lower()
    assert h.stub.executed == [] and h.log.state("L2") != "Running"


def test_prompt_sends_unapproved_line_requests_to_the_code_gate():
    import agent
    text = agent.PROMPTS["critical_instructions"]
    assert "without approval" in text and "call mark_line" in text
