"""The route goes to the detector before the car moves (Claude-written, 2026-11-28): the rules
of MotionExecutor.announce and RosRobotIO.route_checked, without ROS topics or a car."""
from __future__ import annotations

import threading

import pytest

from navigation.executor import ExecParams, MotionExecutor
from navigation.ros_io import RosRobotIO


class IO:
    """Time passes in sleep(). answer(t) is what route_checked says, stop(t) the safety stop."""

    def __init__(self, answer=lambda t: True, stop=lambda t: None):
        self.t, self.answer, self.stop, self.agent_stop, self.paths = 0.0, answer, stop, None, []

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt

    def publish_path(self, pts, heading=None):
        self.paths.append(list(pts))
        return f"id{len(self.paths)}"

    def route_checked(self, token):
        assert token == f"id{len(self.paths)}"
        return self.answer(self.t)

    def stop_requested(self):
        return self.agent_stop or self.stop(self.t)


def make(io):
    ex = MotionExecutor.__new__(MotionExecutor)
    ex.io, ex.p = io, ExecParams()
    return ex


ROUTE = [(0.0, 0.0), (1.0, 0.0)]


def test_waits_for_the_detector_then_goes_at_once():
    io = IO(answer=lambda t: t > 0.4)
    assert make(io).announce(ROUTE) is None
    assert io.paths == [ROUTE] and 0.4 < io.t < 1.0


def test_a_route_nobody_checked_is_refused():
    io = IO(answer=lambda t: False)
    assert "has not checked the route" in make(io).announce(ROUTE)
    assert io.t == pytest.approx(ExecParams().route_wait_s, abs=0.2)


def test_lets_the_stop_arrive_after_the_answer():
    # /safety/stop is another topic: the answer may overtake it by a few ms
    io = IO(stop=lambda t: "object" if t > 0.05 else None)
    make(io).announce(ROUTE)
    assert io.stop_requested()                  # what preflight sees next


def test_outlasts_a_stop_left_over_from_the_old_route():
    # a person seen there: the detector holds the stop for 3 s more (SF-3)
    io = IO(stop=lambda t: "person gone" if t < 3.1 else None)
    assert make(io).announce(ROUTE) is None
    assert io.stop_requested() is None and 3.1 <= io.t < 4.0


def test_does_not_outlast_a_stop_on_the_new_route():
    io = IO(stop=lambda t: "object in path")
    make(io).announce(ROUTE)
    assert io.stop_requested() and io.t < 5.0   # preflight refuses


def test_an_agent_stop_ends_the_wait():
    io = IO(answer=lambda t: False)
    io.agent_stop = "stop requested by Ctrl+C"
    assert make(io).announce(ROUTE) is None and io.t < 0.3
    io = IO(stop=lambda t: "person")
    io.agent_stop = "stop requested by Ctrl+C"
    make(io).announce(ROUTE)
    assert io.t < 0.5 and io.stop_requested()


def test_an_older_detector_behaves_as_before():
    io = IO(answer=lambda t: None)
    assert make(io).announce(ROUTE) is None     # preflight then decides on /safety/stop alone


def ros_io():
    io = RosRobotIO.__new__(RosRobotIO)
    io.lock, io._safety_reason, io._checked_path = threading.Lock(), "", None
    return io


def status(io, text):
    io._on_safety_status(type("M", (), {"data": text})())


def test_only_the_exact_route_counts():
    io = ros_io()
    assert io.route_checked("5.1") is None      # nothing heard: nothing known
    status(io, '{"stop": false, "reason": "clear"}')
    assert io.route_checked("5.1") is None      # an older detector
    status(io, '{"stop": false, "reason": "clear", "path_stamp": "4.9"}')
    assert io.route_checked("5.1") is False     # the previous route
    status(io, '{"stop": false, "reason": "clear", "path_stamp": "5.1"}')
    assert io.route_checked("5.1") is True
    status(io, '{"stop": true, "reason": "no lidar scans", "path_stamp": ""}')
    assert io.route_checked("5.1") is False     # blind again: no longer checked


# ── the path stays after a stop, and goes after a finished move ──
class FakeExecutor:
    def __init__(self, status):
        self.status = status

    def execute_line(self, lid):
        return {"status": self.status}

    def go_to(self, goal, heading):
        return {"status": self.status}


@pytest.mark.parametrize("status, erased", [("done", True), ("aborted", False), ("refused", False)])
@pytest.mark.parametrize("move", ["line", "drive"])
def test_the_path_is_erased_only_after_a_finished_move(status, erased, move):
    from navigation.api import Navigator
    nav = Navigator.__new__(Navigator)
    nav.busy, nav.io, nav.executor = threading.Lock(), IO(), FakeExecutor(status)
    nav.mission = type("M", (), {"dock": (0.2, 0.4, 0.0)})()
    nav.execute_line("L1") if move == "line" else nav.go_to(1.0, 0.5)
    assert nav.io.paths == ([[]] if erased else []) and not nav.busy.locked()


def test_stopping_keeps_the_path():
    io = IO()
    io.cmd = io.pen = lambda *a: None
    ex = make(io)
    ex.pen_log = []
    ex.stop()
    assert io.paths == []


# ── a move starts only after the announcement, and only if nothing objects ──
def moving(io, why="", **over):
    """execute_line up to the first stroke, with the planner left out."""
    from navigation.executor import MotionExecutor as ME
    ex = make(io)
    ex.p.dry_run = True
    io.pose = lambda: (0.0, 0.0, 0.0)
    io.loc_state = lambda: "ok"
    io.loc_age = io.loc_sigma_xy = lambda: 0.0
    io.drive_problem = lambda: None
    io.pen_state = lambda: 0
    io.cmd = io.pen = lambda *a: None
    ex.planner = type("P", (), {"m": type("M", (), {"line": lambda s, i: type("L", (), {"length": 1.0})()})()})()
    ex.done, ex.partial, ex.pen_log, ex.start_checks, ex.live, ex.max_silence = set(), {}, [], [], None, 0.0
    ex.started = []
    ex._job_for = lambda lid: ({"strokes": [{"index": 0, "from_m": 0, "to_m": 1, "draw": {
        "pen_start": (0, 0), "pen_end": (1, 0)}}]}, "", ROUTE)
    ex._run_stroke = lambda st, log: ex.started.append((len(io.paths), io.t))
    ex.drawn_intervals = lambda lid, logs=None: []
    return ex


def test_a_line_starts_after_its_route_was_announced_and_checked():
    io = IO(answer=lambda t: t > 0.3)
    ex = moving(io)
    assert ex.execute_line("L1")["status"] == "done"
    assert ex.started and ex.started[0][0] == 1 and ex.started[0][1] > 0.3


@pytest.mark.parametrize("io", [IO(answer=lambda t: False), IO(stop=lambda t: "object in path"),
                                IO(stop=lambda t: "object" if t > 0.12 else None)])
def test_a_line_does_not_start_on_an_unchecked_route_or_a_stop(io):
    ex = moving(io)
    r = ex.execute_line("L1")
    assert r["status"] == "refused" and ex.started == []
