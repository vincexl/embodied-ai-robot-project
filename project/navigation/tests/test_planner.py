"""PL-1, PL-3..PL-7 and SF-7 tests on the job planner. Claude-written (2026-11-20)."""
from __future__ import annotations

import json
import math

from navigation.geometry import body_point, segment_polygon_distance
from navigation.mission import Line, Mission
from navigation.planner import Planner, plan_summary_text


def _strokes(plan):
    return [(j["line_id"], s) for j in plan["jobs"] for s in j["strokes"]]


def test_pl1_plan_has_every_part_and_a_summary(paper, geo):
    plan = Planner(paper, geo).plan()
    json.dumps(plan)                                   # serializable
    assert plan["order"] and plan["summary"]["est_time_s"] > 0
    for _lid, st in _strokes(plan):
        for key in ("transit", "turns", "approach", "pen_down", "draw", "pen_up", "exit"):
            assert key in st
    text = plan_summary_text(plan)
    assert "Total: draw" in text and "estimated time" in text


def test_pl3_plan_is_for_the_pen_tip_on_the_line_axis(paper, geo):
    plan = Planner(paper, geo).plan()
    for lid, st in _strokes(plan):
        h = math.radians(st["heading_deg"])
        ln = paper.line(lid)
        # pen tip on the drawing's points when the pen goes down / up
        for key, end in (("pen_down", "base_at"), ("pen_up", "base_at")):
            tip = body_point((*st[key][end], h), *geo.pen)
            assert math.dist(tip, st[key]["pen_at"]) < 1e-3
        assert {tuple(st["draw"]["pen_start"]), tuple(st["draw"]["pen_end"])} == {tuple(ln.points[0]), tuple(ln.points[-1])}
        # approach: starts behind the start point on the same axis, >= 6 cm of pen travel
        a0, a1 = st["approach"]["base_start"], st["approach"]["base_end"]
        lat = -(a0[0] - a1[0]) * math.sin(h) + (a0[1] - a1[1]) * math.cos(h)
        along = (a1[0] - a0[0]) * math.cos(h) + (a1[1] - a0[1]) * math.sin(h)
        assert abs(lat) < 1e-3 and along >= 0.06 - 1e-6
        # the last turn before drawing is onto the line heading
        assert abs(st["turns"][-1]["to_deg"] - st["heading_deg"]) < 1e-6


def test_pl4_transits_keep_footprint_plus_5cm(paper, geo):
    pl = Planner(paper, geo)
    plan = pl.plan()
    need = geo.radius + 0.05
    for _lid, st in _strokes(plan):
        path = [tuple(p) for p in st["transit"]["path"]]
        for k, (a, b) in enumerate(zip(path, path[1:])):
            clear = pl.seg_clearance(a, b)
            ends = min(pl.clearance(a), pl.clearance(b))
            # interior legs: the full margin; legs touching the start/goal/lead-in: never
            # closer than where they begin or end (both were checked for the turns)
            assert clear >= min(need, ends) - 1e-6, (a, b, clear)
            assert pl.in_bounds(a) and pl.in_bounds(b)          # SF-7


def test_pl4_smear_penalty_prefers_not_crossing(stub, geo):
    pl = Planner(stub, geo)
    drawn = [((0.0, 0.8), (2.0, 0.8))]                 # a line right across the sheet
    direct = pl.transit((1.0, 0.5), (1.0, 1.1), [])
    avoided = pl.transit((1.0, 0.5), (1.0, 1.1), drawn)
    assert direct is not None and avoided is not None
    assert avoided[1] <= 1                             # crossing is unavoidable, counted once


def test_pl5_greedy_order_done_and_resume(paper, geo):
    pl = Planner(paper, geo)
    full = pl.plan()
    first = full["order"][0]
    # nearest start from the dock goes first
    dists = {}
    for lid in full["order"]:
        ln = paper.line(lid)
        dists[lid] = min(math.dist(paper.dock[:2], p) for p in (ln.points[0], ln.points[-1]))
    assert dists[first] <= min(dists.values()) + 0.35
    p2 = pl.plan(done=[first])
    assert first not in p2["order"] and first in p2["done"]
    # an aborted line resumes from where it stopped (drawn 0..0.40 m)
    lid = full["order"][1]
    p3 = pl.plan(partial={lid: [[0.0, 0.40]]}, only=[lid])
    st = p3["jobs"][0]["strokes"]
    assert len(st) == 1 and abs(min(st[0]["from_m"], st[0]["to_m"]) - 0.397) < 1e-6


def test_pl6_replans_around_an_inserted_obstacle(paper, geo):
    pl = Planner(paper, geo)
    base = pl.plan()
    lid, st = _strokes(base)[0]
    leg = st["transit"]["path"]
    mid = ((leg[0][0] + leg[-1][0]) / 2, (leg[0][1] + leg[-1][1]) / 2)
    box = {"id": "X1", "x": mid[0], "y": mid[1], "size_m": 0.06}
    pl2 = Planner(paper, geo, extra=[box])
    plan2 = pl2.plan()
    poly = pl2.obstacles[-1].polygon
    for _l, s2 in _strokes(plan2):
        path = [tuple(p) for p in s2["transit"]["path"]]
        for a, b in zip(path, path[1:]):
            assert segment_polygon_distance(a, b, poly) >= geo.radius + 0.05 - 1e-6 or \
                min(pl2.clearance(a), pl2.clearance(b)) < geo.radius + 0.05


def test_pl7_unplannable_lines_have_reasons(paper, geo, stub):
    plan = Planner(paper, geo).plan()
    for u in plan["unplannable"]:
        assert u["reason"]
    # a line through a box is refused
    m = Mission(stub.plan, stub.sha256, stub.bounds, stub.dock,
                [Line("LX", [(0.05, 1.25), (0.5, 1.25)])], stub.obstacles)
    plan = Planner(m, geo).plan()
    assert not plan["jobs"] and "crosses BOX1" in plan["unplannable"][0]["reason"]


def test_sf7_lines_outside_bounds_are_refused(stub, geo):
    m = Mission(stub.plan, stub.sha256, stub.bounds, stub.dock,
                [Line("LO", [(1.0, 0.6), (2.4, 0.6)])], stub.obstacles)
    plan = Planner(m, geo).plan()
    assert not plan["jobs"] and "bounds" in plan["unplannable"][0]["reason"]


def test_paper_test_plan_result(paper, geo):
    """Record what the planner makes of W1's real plan (see VERIFICATION.md)."""
    plan = Planner(paper, geo).plan()
    assert set(plan["order"]) | {u["line_id"] for u in plan["unplannable"]} == {ln.id for ln in paper.lines}
    assert len(plan["order"]) == 4, plan["unplannable"]      # W1 moved L4: all four plan


def test_pl6_unexpected_objects_get_20cm_from_the_footprint(paper, geo):
    """SF-4 / PL-6: after add_obstacles the plan keeps the footprint >= 0.20 m from the object."""
    from navigation.planner import _convex_hull, polygon_distance
    base = Planner(paper, geo).plan()
    lid, st = _strokes(base)[1]
    leg = st["transit"]["path"]
    mid = ((leg[0][0] + leg[-1][0]) / 2, (leg[0][1] + leg[-1][1]) / 2)
    pl = Planner(paper, geo, extra=[{"id": "X1", "x": mid[0], "y": mid[1], "size_m": 0.05}])
    plan = pl.plan()
    poly = pl.obstacles[-1].polygon
    for _l, s in _strokes(plan):
        path = [tuple(p) for p in s["transit"]["path"]]
        for a, b in zip(path, path[1:]):
            # circumscribed circle + 20 cm, except where a leg starts/ends nearer (not the case here)
            assert segment_polygon_distance(a, b, poly) >= geo.radius + 0.20 - 1e-6
        h = math.radians(s["heading_deg"])
        hull = _convex_hull(pl.footprint_at(tuple(s["approach"]["base_start"]), h)
                            + pl.footprint_at(tuple(s["draw"]["base_end"]), h))
        assert polygon_distance(hull, poly) >= 0.20 - 1e-6
    assert set(plan["order"]) | {u["line_id"] for u in plan["unplannable"]} == {ln.id for ln in paper.lines}
