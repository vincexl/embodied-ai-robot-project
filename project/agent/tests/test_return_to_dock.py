"""The drive back to the dock when a job finishes (Claude-written, 2026-11-28).

Clean job: automatic, and never by clearing a stop. Anything else: only after a yes."""
from __future__ import annotations

import math

import pytest

from conftest import OBJ
from job_runner import Settings

ON = Settings(poll_s=0.05, return_to_dock=True)
ASK = "Drive back to the dock"


@pytest.fixture
def make(harness):
    def build(answers=(), settings=ON, results=None, on_drive=None):
        h = harness(answers, settings=settings)
        h.calls = []                            # (x, y, clear_stop)
        real, queue = h.stub.go_to, list(results or [])

        def go_to(x, y, clear_stop=True):
            h.calls.append((x, y, clear_stop))
            if on_drive:
                on_drive(h)
            return queue.pop(0) if queue else real(x, y)
        h.stub.go_to = go_to
        h.dock = (h.mission.dock["x"], h.mission.dock["y"])
        return h
    return build


def asked(h, start):
    return [p for p in h.op.prompts if p.startswith(start)]


def test_clean_job_drives_home_without_asking_or_clearing_a_stop(make):
    h = make(["y"] * 4)
    report = h.runner.run_job()
    assert h.calls == [(*h.dock, False)]        # False: a stop would have stayed in force
    assert report["return_to_dock"]["status"] == "done" and not asked(h, ASK)
    p = h.io.pose()
    assert math.dist((p["x"], p["y"]), h.dock) < 1e-6
    home = next(i for i, t in enumerate(h.said) if "driving back to the dock" in t)
    assert home < next(i for i, t in enumerate(h.said) if t.startswith("Job finished"))
    assert h.runner.job_state == "finished"


@pytest.mark.parametrize("answer, drives", [("y", True), ("n", False), ("abort", False)])
def test_a_skipped_line_means_ask_first(make, answer, drives):
    h = make(["skip", "y", "y", "y", answer])
    report = h.runner.run_job()
    assert len(asked(h, ASK)) == 1
    assert h.calls == ([(*h.dock, True)] if drives else [])
    assert report["return_to_dock"]["status"] == ("done" if drives else "declined")
    assert any(r.get("kind") == "answer" and r["prompt"].startswith(ASK) for r in h.log.records())


def test_a_stop_that_was_retried_to_done_still_means_ask_first(make):
    h = make(["y", "r", "y", "y", "y", "y", "n"])
    first = h.runner.make_plan()["order"][0]
    h.stub.results[first] = [{"line_id": first, "status": "aborted", "progress_m": 0.0,
                              "reason": "localization silent"}]
    report = h.runner.run_job()
    assert sorted(report["done"]) == ["L1", "L2", "L3", "L4"]
    assert len(asked(h, ASK)) == 1 and h.calls == []


def test_a_job_that_drew_nothing_asks(make):
    # take edge1b: L2 became unplannable after "plan around", the job "finished" with no line
    # drawn, and the first version would have driven off without a word
    h = make(["n", "n", "n", "n", "n"])
    h.io.x += 0.5                               # away from the dock
    report = h.runner.run_job()
    assert len(asked(h, ASK)) == 1 and h.calls == []
    assert report["return_to_dock"]["status"] == "declined"


def test_a_job_with_nothing_left_to_draw_asks(make):
    h = make(["y"] * 4 + ["n"])
    h.runner.run_job()                          # all four drawn, home without asking
    h.calls.clear()
    h.io.x += 0.5                               # someone moved the car
    report = h.runner.run_job()                 # "mark all" again: nothing to do, no approval given
    assert report["outcome"] == "finished"
    assert len(asked(h, ASK)) == 1 and h.calls == []


def test_a_line_the_planner_could_not_plan_means_ask(make):
    h = make(["y", "y", "y", "n"])
    real = h.stub.plan_job

    def without_l4(*a, **k):
        plan = real(*a, **k)
        plan["order"] = [i for i in plan["order"] if i != "L4"]
        plan["lines"] = [ln for ln in plan["lines"] if ln["id"] != "L4"]
        plan["unplannable"] = [{"id": "L4", "reason": "test"}]
        return plan
    h.stub.plan_job = without_l4
    h.runner.run_job()
    assert len(asked(h, ASK)) == 1 and h.calls == []


def test_an_object_anywhere_refuses_the_drive_like_a_line(make):
    h = make(["y"] * 4 + ["s"])
    real = h.stub.execute_line

    def then_object(lid):
        r = real(lid)
        if lid == h.runner.plan["order"][-1]:
            h.after = True
        return r
    h.stub.execute_line = then_object
    h.after = False
    objects = h.io.objects
    # the object shows up only once the last line is in the log as Done
    h.io.objects = lambda: (([dict(OBJ)], 0.0) if h.after and not h.log.ids_in("Running")
                            else objects())
    report = h.runner.run_job()
    assert h.calls == [] and report["return_to_dock"]["status"] == "refused"
    assert "Unexpected object" in report["return_to_dock"]["reason"]


def test_an_object_during_the_drive_stops_it(make):
    import threading
    released = threading.Event()

    def on_drive(h):
        h.io.set_objects([dict(OBJ)])
        released.wait(5)
    h = make(["y"] * 4 + ["s"], results=[{"status": "aborted", "reason": "safety stop"}],
             on_drive=on_drive)
    stop = h.stub.stop
    h.stub.stop = lambda: (stop(), released.set())
    report = h.runner.run_job()
    assert released.is_set() and h.io.stop_calls >= 1
    assert "Unexpected object" in report["return_to_dock"]["reason"]


def test_a_stopped_drive_is_retried_only_after_a_recorded_yes(make):
    h = make(["y"] * 4 + ["r"], results=[{"status": "aborted", "reason": "no lidar scans"}])
    report = h.runner.run_job()
    assert [c[2] for c in h.calls] == [False, True]     # cleared only with the operator's r
    assert report["return_to_dock"]["status"] == "done"


@pytest.mark.parametrize("answer", ["s", "abort"])
def test_the_operator_can_leave_the_car(make, answer):
    h = make(["y"] * 4 + [answer], results=[{"status": "aborted", "reason": "no lidar scans"}])
    report = h.runner.run_job()
    assert len(h.calls) == 1 and report["return_to_dock"]["status"] == "aborted"


def test_no_drive_on_a_low_battery(make):
    h = make(["y"] * 4 + ["s"])
    real = h.stub.execute_line

    def drain(lid):
        r = real(lid)
        if lid == h.runner.plan["order"][-1]:
            h.io.battery_mv = 10500
        return r
    h.stub.execute_line = drain
    report = h.runner.run_job()
    assert h.calls == [] and "battery" in report["return_to_dock"]["reason"]


def test_aborted_job_leaves_the_car(make):
    h = make(["y", "a"])
    h.io.scenario["L1"] = {"object": dict(OBJ)}
    h.io.scenario["L2"] = {"object": dict(OBJ)}
    report = h.runner.run_job()
    assert report["outcome"].startswith("aborted")
    assert h.calls == [] and "return_to_dock" not in report


def test_off_switch(make):
    h = make(["y"] * 4, settings=Settings(poll_s=0.05, return_to_dock=False))
    assert "return_to_dock" not in h.runner.run_job() and h.calls == []
