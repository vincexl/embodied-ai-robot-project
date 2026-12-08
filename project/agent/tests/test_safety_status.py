"""A safety stop shows in the status report, and the route is checked before the object reports
are read (Claude-written, 2026-11-28, take edge1b: "ready: true" while the car could not move)."""
from __future__ import annotations

import pytest

import car_tools
from conftest import OBJ
from job_runner import Settings


def status(h):
    car_tools.configure(h.runner)
    return car_tools.get_car_status.invoke({})


def test_clear_is_ready(harness):
    h = harness()
    h.io.safety = {"stop": False, "reason": "clear"}
    assert status(h)["ready"] is True


@pytest.mark.parametrize("reason", ["person in path", "no lidar scans", "object inside 20 cm margin"])
def test_a_safety_stop_is_not_ready_and_says_why(harness, reason):
    h = harness()
    h.io.safety = {"stop": True, "reason": reason, "checking": "route"}
    s = status(h)
    assert s["ready"] is False and reason in s["reason"]


def test_a_stop_straight_ahead_says_that_no_route_is_set(harness):
    h = harness()
    h.io.safety = {"stop": True, "reason": "unexpected object in path", "checking": "straight ahead"}
    assert "a job will check its own route first" in status(h)["reason"]


def test_a_silent_detector_is_not_ready(harness):
    h = harness()
    h.io.safety_status = lambda: ({"stop": False, "reason": "clear"}, 2.0)
    assert status(h)["ready"] is False and "silent" in status(h)["reason"]


def test_battery_and_pen_come_first(harness):
    h = harness()
    h.io.safety = {"stop": True, "reason": "person in path"}
    h.io.battery_mv = 10500
    assert "battery" in status(h)["reason"]


def test_the_status_report_is_not_a_motion_gate(harness):
    # the job has its own route checked; blocking it here would be the old deadlock again
    h = harness(["y"] * 4)
    h.io.safety = {"stop": True, "reason": "unexpected object in path", "checking": "straight ahead"}
    assert h.runner.run_job()["outcome"] == "finished"


def test_each_line_has_its_route_checked_before_its_objects_are_read(harness):
    h = harness(["y"] * 4)
    h.stub.preview = lambda line_id, goal: h.events.append(("preview", line_id))
    real = h.io.objects
    h.io.objects = lambda: (h.events.append(("objects", "")), real())[1]
    run = h.stub.execute_line
    h.stub.execute_line = lambda lid: (h.events.append(("run", lid)), run(lid))[1]
    h.runner.run_job()
    for lid in h.runner.plan["order"]:
        i = h.events.index(("preview", lid))
        j = h.events.index(("run", lid))
        assert i < j and ("objects", "") in h.events[i:j]


def test_an_object_that_is_not_on_the_lines_route_does_not_ask(harness):
    h = harness(["y"] * 4)
    h.io.set_objects([dict(OBJ)])               # reported for the route of the last, stopped move
    h.stub.preview = lambda line_id, goal: h.io.set_objects([])     # not on this line's route
    assert h.runner.run_job()["outcome"] == "finished"
    assert not any(p.startswith("Unexpected object") for p in h.op.prompts)


def test_an_object_on_the_lines_route_still_asks(harness):
    h = harness(["y", "a"])
    h.stub.preview = lambda line_id, goal: h.io.set_objects([dict(OBJ)])
    assert h.runner.run_job()["outcome"].startswith("aborted")
    assert any(p.startswith("Unexpected object") for p in h.op.prompts) and h.stub.executed == []


def test_the_dock_drive_checks_its_route_too(harness):
    h = harness(["y"] * 4 + ["s"], settings=Settings(poll_s=0.05, return_to_dock=True))
    d = h.mission.dock

    def preview(line_id, goal):
        if goal is not None:
            assert goal == (d["x"], d["y"])
            h.io.set_objects([dict(OBJ)])
    h.stub.preview = preview
    r = h.runner.run_job()
    assert r["return_to_dock"]["status"] == "refused" and "Unexpected object" in r["return_to_dock"]["reason"]
