"""Roll-on after a line (Claude-written, 2026-11-30): with a line check running the car drives
straight on about 14 cm with the pen up, so the downward camera behind the pen passes over
the end of the stroke, and then comes back to the line end."""
from __future__ import annotations

import math

import pytest

from conftest import make_world
from navigation.executor import PEN_DOWN, PEN_UP
from navigation.geometry import body_point
from navigation.sim2d import trace_metrics


def test_no_roll_on_without_a_line_check(paper, geo):
    _sim, _loc, io, ex, init = make_world(paper, geo)
    assert init.ok, init.reason
    plan = ex.planner.plan(start=io.pose())
    result = ex.execute_line(plan["jobs"][0]["line_id"])
    assert result["status"] == "done" and result["roll_on_m"] == 0.0


def test_roll_on_with_the_pen_up_and_back_to_the_line_end(paper, geo):
    sim, _loc, io, ex, init = make_world(paper, geo)
    assert init.ok, init.reason
    io.line_camera_active = lambda: True
    plan = ex.planner.plan(start=io.pose())
    job = plan["jobs"][0]
    st = job["strokes"][0]
    a, b = tuple(st["draw"]["pen_start"]), tuple(st["draw"]["pen_end"])
    h = math.atan2(b[1] - a[1], b[0] - a[0])
    ex.record_trace = True
    n0 = len(sim.trace)
    result = ex.execute_line(job["line_id"])
    assert result["status"] == "done", result
    assert 0.03 <= result["roll_on_m"] <= 0.145, result["roll_on_m"]
    # the ink is the line and nothing more: the pen was up for the whole roll-on
    pts = [p for seg in sim.trace[n0:] for p in seg]
    m = trace_metrics(pts, a, b)
    assert m["end_error_mm"] <= 20.0 and m["start_error_mm"] <= 20.0, m
    past_end = max((p[0] - b[0]) * math.cos(h) + (p[1] - b[1]) * math.sin(h) for p in pts)
    assert past_end < 0.01, past_end
    # the car really went past the line end by the roll-on ...
    far = max((t["pose"][0] - b[0]) * math.cos(h) + (t["pose"][1] - b[1]) * math.sin(h)
              + ex.pen_offset[0] for t in ex.trace if not t["drawing"])
    assert far == pytest.approx(result["roll_on_m"], abs=0.02)
    # ... and is back where the plan expects it for the next move (line end, minus any back-off)
    tip = body_point(sim.true, *ex.pen_offset)
    behind = (b[0] - tip[0]) * math.cos(h) + (b[1] - tip[1]) * math.sin(h)
    assert behind == pytest.approx(st["exit"]["back_off_m"], abs=0.02)
    cmds = [c for _t, c in sim.pen_cmds]
    assert cmds[-1] == PEN_UP and sim.pen_state == 0
    last_down = max(i for i, c in enumerate(cmds) if c == PEN_DOWN)
    assert PEN_UP in cmds[last_down:]


def test_roll_on_stops_short_of_the_sheet_edge_and_of_a_box(paper, geo):
    _sim, _loc, _io, ex, _init = make_world(paper, geo)
    (x0, y0), (x1, y1) = paper.bounds
    front = max(p[0] for p in geo.footprint)          # how far the body reaches ahead of base_link
    # plenty of room in the middle of the sheet
    assert ex.roll_on_room((1.0, 0.44), 0.0) == pytest.approx(0.14)
    # heading for the top edge with 0.10 m between the car's front and the edge
    room = ex.roll_on_room((1.0, y1 - front - 0.10), math.pi / 2)
    assert 0.085 <= room <= 0.10 + 1e-9, room
    # already at the edge: no roll-on
    assert ex.roll_on_room((1.0, y1 - front - 0.01), math.pi / 2) == 0.0
    # a mapped box straight ahead, about 6 cm in front of the car: the roll-on ends with the
    # body still the drawing margin away from it, and 2 cm more would be too close
    from navigation.planner import polygon_distance
    box = paper.obstacles[0].polygon
    cx = sum(p[0] for p in box) / len(box)
    low = min(p[1] for p in box)
    base = (cx, low - front - 0.06)
    room = ex.roll_on_room(base, math.pi / 2)
    assert room < 0.14, room
    margin = ex.planner.p.draw_margin_m
    at_end = ex.planner.footprint_at((base[0], base[1] + room), math.pi / 2)
    too_far = ex.planner.footprint_at((base[0], base[1] + room + 0.02), math.pi / 2)
    assert polygon_distance(at_end, box) >= margin - 1e-9
    assert polygon_distance(too_far, box) < margin


def test_roll_on_can_be_switched_off(paper, geo, monkeypatch):
    monkeypatch.setenv("ROLL_ON_M", "0")
    from navigation.executor import ExecParams, MotionExecutor
    from navigation.planner import Planner
    _sim, _loc, io, _ex, init = make_world(paper, geo)
    assert init.ok
    io.line_camera_active = lambda: True
    ex = MotionExecutor(io, Planner(paper, geo), ExecParams())
    plan = ex.planner.plan(start=io.pose())
    assert ex.execute_line(plan["jobs"][0]["line_id"])["roll_on_m"] == 0.0


def _pen_up_time(sim, after=0.0):
    """Time of the first pen-up that follows a pen-down."""
    downs = [t for t, c in sim.pen_cmds if c == PEN_DOWN and t >= after]
    return next(t for t, c in sim.pen_cmds if c == PEN_UP and t > downs[-1])


def _first_line(ex, io):
    plan = ex.planner.plan(start=io.pose())
    job = plan["jobs"][0]
    st = job["strokes"][0]
    a, b = tuple(st["draw"]["pen_start"]), tuple(st["draw"]["pen_end"])
    return job["line_id"], st, a, b, math.atan2(b[1] - a[1], b[0] - a[0])


def test_a_data_gap_during_the_roll_on_does_not_fail_the_finished_line(paper, geo):
    """Camera test on the car, 2026-11-30: the lidar went silent for a moment during the
    roll-on and a completely drawn line came back 'stopped' with nothing left to draw."""
    sim, _loc, io, ex, init = make_world(paper, geo)
    assert init.ok, init.reason
    io.line_camera_active = lambda: True
    lid, st, a, b, h = _first_line(ex, io)
    state = {"from": None}

    def stop_fn(t):
        ups = [tt for tt, c in sim.pen_cmds if c == PEN_UP]
        downs = [tt for tt, c in sim.pen_cmds if c == PEN_DOWN]
        if downs and ups and ups[-1] > downs[-1] and state["from"] is None and sim.v > 0.02:
            state["from"] = t                              # the roll-on is under way
        if state["from"] is not None and state["from"] + 0.3 <= t < state["from"] + 1.1:
            return "/safety/stop is true (no lidar scans)"
        return None
    io.stop_fn = stop_fn
    result = ex.execute_line(lid)
    assert result["status"] == "done", result
    assert "no lidar scans" in result["after_line_stop"]
    assert lid in ex.done and lid not in ex.partial
    # it waited for the gap to pass and came back to the planned exit point
    tip = body_point(sim.true, *ex.pen_offset)
    behind = (b[0] - tip[0]) * math.cos(h) + (b[1] - tip[1]) * math.sin(h)
    assert behind == pytest.approx(st["exit"]["back_off_m"], abs=0.02)
    assert sim.pen_state == 0


def test_an_object_during_the_roll_on_stops_the_car_there_and_the_line_still_counts(paper, geo):
    sim, _loc, io, ex, init = make_world(paper, geo)
    assert init.ok, init.reason
    io.line_camera_active = lambda: True
    lid, st, a, b, h = _first_line(ex, io)
    state = {"from": None}

    def stop_fn(t):
        ups = [tt for tt, c in sim.pen_cmds if c == PEN_UP]
        downs = [tt for tt, c in sim.pen_cmds if c == PEN_DOWN]
        if downs and ups and ups[-1] > downs[-1] and state["from"] is None and sim.v > 0.02:
            state["from"] = t
        return "/safety/stop is true (unexpected object in path)" if state["from"] is not None else None
    io.stop_fn = stop_fn
    result = ex.execute_line(lid)
    assert result["status"] == "done", result              # the ink is all there
    assert "unexpected object" in result["after_line_stop"]
    t_stop = state["from"]
    moved_after = [abs(v) for t, v, _w, _pen in io.cmds if t > t_stop + 0.5]
    assert max(moved_after, default=0.0) == 0.0            # no motion while the object is there
    tip = body_point(sim.true, *ex.pen_offset)
    past = (tip[0] - b[0]) * math.cos(h) + (tip[1] - b[1]) * math.sin(h)
    assert 0.0 < past < 0.14                               # it stands where it stopped
    assert sim.pen_state == 0


def test_the_car_will_not_turn_in_place_into_a_box(paper, geo):
    from navigation.executor import Abort
    _sim, _loc, io, ex, init = make_world(paper, geo)
    assert init.ok
    pose = io.pose()
    # a made-up box right beside the car, inside the circle its body sweeps when it turns
    ex.planner.obstacles.append(type(paper.obstacles[0])(
        id="NEAR", layer="EQUIPMENT", mapped=True, height_m=0.2,
        polygon=[(pose[0] - 0.05, pose[1] + 0.10), (pose[0] + 0.05, pose[1] + 0.10),
                 (pose[0] + 0.05, pose[1] + 0.16), (pose[0] - 0.05, pose[1] + 0.16)]))
    with pytest.raises(Abort) as err:
        ex.transit([(pose[0], pose[1]), (pose[0] - 0.30, pose[1])])     # needs a half turn
    assert err.value.code == "no_turn_room" and "NEAR" in err.value.reason
    assert all(abs(w) < 1e-9 for _t, _v, w, _p in io.cmds)              # it did not start turning

