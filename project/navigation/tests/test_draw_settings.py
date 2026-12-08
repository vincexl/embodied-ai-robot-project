"""Drawing settings that the agent's line tuner changes between lines: speed, steering
look-ahead and pen depth (Claude-written, 2026-11-30)."""
from __future__ import annotations

from conftest import make_world
from navigation.executor import PEN_DEPTH_BASE, PEN_DEPTH_MAX, PEN_DOWN, ExecParams, MotionExecutor
from navigation.planner import Planner


def test_settings_are_clamped_and_reported(paper, geo):
    _sim, _loc, _io, ex, _init = make_world(paper, geo)
    assert ex.pen_depth_steps is None                 # nothing asked: the firmware's own pen-down
    got = ex.set_draw_settings(v_draw=0.5, lookahead_m=0.001, pen_depth_steps=90)
    assert got == {"v_draw": 0.08, "lookahead_m": 0.04, "pen_depth_steps": PEN_DEPTH_MAX}
    got = ex.set_draw_settings(v_draw=0.04)           # the others stay
    assert got == {"v_draw": 0.04, "lookahead_m": 0.04, "pen_depth_steps": PEN_DEPTH_MAX}


def test_a_line_is_drawn_with_the_settings(paper, geo):
    sim, _loc, io, ex, init = make_world(paper, geo)
    assert init.ok, init.reason
    ex.set_draw_settings(v_draw=0.04, lookahead_m=0.10, pen_depth_steps=62)
    plan = ex.planner.plan(start=io.pose())
    result = ex.execute_line(plan["jobs"][0]["line_id"])
    assert result["status"] == "done", result
    cmds = [c for _t, c in sim.pen_cmds]
    assert cmds[cmds.index(PEN_DOWN) - 1] == PEN_DEPTH_BASE + 62    # just before the pen-down
    assert cmds.count(PEN_DEPTH_BASE + 62) == 1                     # once per stroke, not per resend
    assert sim.pen_state == 0                                       # the setting moved no pen
    draw_v = [v for _t, v, _w, pen in io.cmds if pen == 1 and v > 0]
    assert 0.035 < max(draw_v) <= 0.04 + 1e-9
    assert result["max_lateral_error_mm"] < 15.0


def test_depth_from_the_environment_and_none_in_a_dry_run(paper, geo, monkeypatch):
    sim, _loc, io, _ex, _init = make_world(paper, geo)
    monkeypatch.setenv("PEN_DEPTH_STEPS", "64")
    ex = MotionExecutor(io, Planner(paper, geo))
    assert ex.pen_depth_steps == 64
    monkeypatch.setenv("PEN_DEPTH_STEPS", "400")
    assert MotionExecutor(io, Planner(paper, geo)).pen_depth_steps == PEN_DEPTH_MAX
    monkeypatch.setenv("PEN_DEPTH_STEPS", "abc")
    assert MotionExecutor(io, Planner(paper, geo)).pen_depth_steps is None
    dry = MotionExecutor(io, Planner(paper, geo), ExecParams(dry_run=True))
    dry.set_draw_settings(pen_depth_steps=62)
    plan = dry.planner.plan(start=io.pose())
    assert dry.execute_line(plan["jobs"][0]["line_id"])["status"] == "done"
    assert not any(c >= 100 or c == PEN_DOWN for _t, c in sim.pen_cmds)   # pen up: no depth, no pen-down
