"""The executor reports what is drawn of the line it is drawing, while it draws.

Claude-written (2026-11-21, W7 integration): the agent logs it about once a second so a
killed agent resumes from there (AG-5, PL-5).
"""
from types import SimpleNamespace

from navigation.executor import MotionExecutor, StrokeLog


def _executor():
    planner = SimpleNamespace(robot=SimpleNamespace(pen=(0.1635, 0.0)))
    return MotionExecutor(io=None, planner=planner)


def test_drawn_intervals_while_running_and_after():
    ex = _executor()
    ex.partial = {"L2": [[0.0, 0.1]]}
    lg = StrokeLog("L2", 0, 0.58, 0.1, (1.30, 0.8), (0.82, 0.8))   # drawn in reverse
    ex.live = ("L2", [lg])
    assert ex.drawn_intervals("L2") == [[0.0, 0.1]]                  # nothing drawn yet
    lg.drawn_m = 0.25
    assert ex.drawn_intervals("L2") == [[0.0, 0.1], [0.33, 0.58]]
    assert ex.drawn_intervals("L1") == []                            # not the live line
    ex.live = None
    assert ex.drawn_intervals("L2") == [[0.0, 0.1]]


def test_safety_stop_reason_comes_from_the_detector():
    """Live S5: a lidar dropout stopped the line as "object in the path"; W4 said "no lidar scans"."""
    import pytest
    ros_io = pytest.importorskip("navigation.ros_io")
    assert ros_io.safety_reason_text("no lidar scans") == "no lidar scans"
    assert ros_io.safety_reason_text("") == "object in the path"
