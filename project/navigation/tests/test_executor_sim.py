"""NV-1..NV-5, PL-2, LC-4, LC-6 in the 2D kinematic simulator (S2/S5-type scenarios).

Claude-written (2026-11-20). Ground truth is the simulator's true pose and pen
trace. Numbers printed with -s go into VERIFICATION.md.
"""
from __future__ import annotations

import math
import statistics

from conftest import make_world
from navigation.executor import PEN_DOWN, PEN_UP
from navigation.sim2d import Faults, trace_metrics


def _p95(v):
    v = sorted(v)
    return v[min(len(v) - 1, int(0.95 * len(v)))]


def _metrics(full_job):
    out = {}
    for lid, (segs, job) in full_job["traces"].items():
        st = job["strokes"][0]["draw"]
        pts = [p for seg in segs for p in seg]
        out[lid] = trace_metrics(pts, tuple(st["pen_start"]), tuple(st["pen_end"]))
    return out


def test_s2_all_plannable_lines_done(full_job):
    res = full_job["results"]
    assert res and all(r["status"] == "done" for r in res.values()), \
        {k: (r["status"], r["reason"]) for k, r in res.items()}
    print("\nS2 results:", {k: {x: r[x] for x in ("drawn_m", "max_lateral_error_mm", "end_error_mm",
                                                  "duration_s")} for k, r in res.items()})


def test_lc6_accuracy_along_the_lines(full_job):
    """LC-6: estimate vs truth while the pen is down: median <= 1 cm, p95 <= 2 cm."""
    errs = [e for e in full_job["io"].errors if e["pen_down"]]
    base = [e["err_m"] for e in errs]
    pen = [e["pen_err_m"] for e in errs]
    allm = [e["err_m"] for e in full_job["io"].errors if e["moving"]]
    print(f"\nLC-6 n={len(base)} base median {statistics.median(base) * 1000:.2f} mm p95 "
          f"{_p95(base) * 1000:.2f} mm max {max(base) * 1000:.2f} mm; pen tip median "
          f"{statistics.median(pen) * 1000:.2f} p95 {_p95(pen) * 1000:.2f} mm; "
          f"all moving: p95 {_p95(allm) * 1000:.2f} mm")
    assert statistics.median(base) <= 0.01 and _p95(base) <= 0.02
    assert statistics.median(pen) <= 0.01 and _p95(pen) <= 0.02


def test_nv2_nv3_straightness_and_end_points(full_job):
    """Ground-truth trace vs the drawing: AC-1 <= 3 mm, AC-2 <= 20 mm, AC-3 <= 1 deg."""
    m = _metrics(full_job)
    print("\nNV-2/NV-3 truth:", m)
    for lid, d in m.items():
        assert d["straightness_mm"] <= 3.0, (lid, d)
        assert d["start_error_mm"] <= 20.0 and d["end_error_mm"] <= 20.0, (lid, d)
        assert d["heading_deg"] <= 1.0, (lid, d)


def test_nv4_speeds(full_job):
    cmds = full_job["io"].cmds
    draw_v = [v for _t, v, _w, pen in cmds if pen == 1 and v > 0]
    assert max(draw_v) <= 0.05 + 1e-9
    assert max(v for _t, v, _w, _p in cmds) <= 0.15 + 1e-9


def test_pl2_pen_down_resent_and_pen_up_for_turns(full_job):
    for r in full_job["results"].values():
        assert r["max_pen_down_gap_s"] <= 1.0
    # turning in place or transit speed: pen must be up
    for t, v, w, pen in full_job["io"].cmds:
        if abs(v) < 0.005 and abs(w) > 0.05:
            assert pen == 0, f"turn with pen state {pen} at t={t:.2f}"
        if v > 0.055:
            assert pen == 0, f"transit speed with pen state {pen} at t={t:.2f}"
    # the pen was never lifted by the firmware watchdog: one ink trace per stroke
    n_strokes = sum(len(j["strokes"]) for j in full_job["plan"]["jobs"])
    assert len(full_job["sim"].trace) == n_strokes


def test_job_path_published(full_job):
    paths = full_job["io"].paths
    assert paths and any(len(p) == 2 for _t, p in paths)


def _one_line(paper, geo, **kw):
    faults = kw.pop("faults", None)
    stop_fn = kw.pop("stop_fn", None)
    sim, loc, io, ex, init = make_world(paper, geo, **kw)
    assert init.ok, init.reason
    if faults:
        io.faults = faults
    io.stop_fn = stop_fn
    lid = ex.planner.plan(start=io.pose())["order"][0]
    return sim, loc, io, ex, lid


def test_s5_lidar_dropped_2s_stops_the_line(paper, geo):
    """LC-4: no accepted update for > 1.5 s while drawing -> pen up, stop, reported."""
    sim, loc, io, ex, lid = _one_line(paper, geo)
    # the drop window is set 3 s after the pen first touches the paper
    io.faults = Faults()
    t_drop = None

    def drop_after_draw_start(t):
        nonlocal t_drop
        if t_drop is None and sim.pen_state == 1:
            t_drop = t + 3.0
            io.faults.drop = [(t_drop, t_drop + 2.0)]
        return None
    io.stop_fn = drop_after_draw_start
    r = ex.execute_line(lid)
    assert r["status"] == "aborted" and r["abort_code"] == "localization_silent", r
    lift = next(t for t, c in ex.pen_log if c == PEN_UP and t > t_drop)
    print(f"\nS5 drop: aborted {lift - t_drop:.2f} s after the last scan; drawn {r['drawn_m']} m")
    assert 1.45 <= lift - t_drop <= 1.75     # 1.5 s limit, give or take one 50 ms tick and scan phase
    assert sim.cmd_now == (0.0, 0.0) or io.cmds[-1][1:3] == (0.0, 0.0)
    assert r["drawn_m"] > 0.05 and r["drawn_intervals"]


def test_s5_false_update_50cm_is_gated_line_completes(paper, geo):
    """LC-3 in the loop: scans that put the robot 50 cm away for 1 s are rejected; the line finishes."""
    sim, loc, io, ex, lid = _one_line(paper, geo)
    state = {}

    def inject(t):
        if "t" not in state and sim.pen_state == 1:
            state["t"] = t + 2.0
            io.faults.shift = [(state["t"], state["t"] + 0.5, (0.5, 0.0, 0.0))]
        return None
    io.stop_fn = inject
    r = ex.execute_line(lid)
    rej = [d for d in loc.rejections if state["t"] <= d["t"] < state["t"] + 0.5]
    print(f"\nS5 false fix: {len(rej)} rejected ({rej[0]['reason'] if rej else ''}); line {r['status']}, "
          f"max lateral {r['max_lateral_error_mm']} mm")
    assert rej and all(not d["accepted"] for d in rej)
    assert r["status"] == "done", r
    assert r["max_lateral_error_mm"] < 15


def test_nv5_lateral_error_aborts_with_pen_up(paper, geo):
    """An 8 cm sideways shove while drawing -> pen tip > 15 mm off -> abort, pen up.

    The abort uses the filtered estimate: it absorbs a sudden jump over a few scans
    while the controller already steers back, so a 3 cm shove peaks at 7 mm and a
    6 cm shove at 14.5 mm (measured, see VERIFICATION.md)."""
    sim, loc, io, ex, lid = _one_line(paper, geo)
    state = {}

    def shove(t):
        if "t" not in state and sim.pen_state == 1:
            state["t"] = t + 2.0
        if "t" in state and t >= state["t"] and "done" not in state:
            x, y, th = sim.true
            sim.true = (x - 0.08 * math.sin(th), y + 0.08 * math.cos(th), th)
            state["done"] = True
        return None
    io.stop_fn = shove
    r = ex.execute_line(lid)
    assert r["status"] == "aborted" and r["abort_code"] == "lateral_error", r
    assert ex.pen_log[-1][1] == PEN_UP


def test_safety_stop_aborts_and_line_resumes(paper, geo):
    """/safety/stop while drawing: wheels stop, pen up, progress kept; a second call finishes the rest."""
    sim, loc, io, ex, lid = _one_line(paper, geo)
    state = {}

    def stop(t):
        if "t" not in state and sim.pen_state == 1:
            state["t"] = t + 4.0
        return "/safety/stop is true" if "t" in state and state["t"] <= t < state["t"] + 1.0 else None
    io.stop_fn = stop
    r1 = ex.execute_line(lid)
    assert r1["status"] == "aborted" and r1["abort_code"] == "safety_stop"
    t_stop_cmd = next(t for t, c in ex.pen_log if c == PEN_UP and t >= state["t"])
    assert t_stop_cmd - state["t"] <= 0.06              # within one control tick
    refused = ex.execute_line(lid)                       # stop still active
    assert refused["status"] == "refused" and "safety stop" in refused["reason"]
    io.sleep(1.2)
    r2 = ex.execute_line(lid)
    assert r2["status"] == "done", r2
    total = r1["drawn_m"] + r2["drawn_m"]
    print(f"\nsafety stop: drawn {r1['drawn_m']} + {r2['drawn_m']} m of {r1['length_m']} m")
    assert abs(total - r1["length_m"]) < 0.02


def test_line_check_missing_stops_drawing(paper, geo):
    sim, loc, io, ex, lid = _one_line(paper, geo)
    state = {}

    def watch(t):
        if "t" not in state and sim.pen_state == 1:
            state["t"] = t + 2.0
        return None
    io.stop_fn = watch
    io.missing_fn = lambda t: "t" in state and t >= state["t"]
    r = ex.execute_line(lid)
    assert r["status"] == "aborted" and r["abort_code"] == "line_missing"


def test_refuses_unknown_and_done_lines(paper, geo):
    sim, loc, io, ex, init = make_world(paper, geo)
    assert "unknown line" in ex.execute_line("L99")["reason"]
    ex.done.add("L1")
    assert "already done" in ex.execute_line("L1")["reason"]


def test_pen_down_only_after_stage_reports_down(full_job):
    """The robot does not start drawing before the stage reports DOWN (0.6 s move)."""
    ex, io = full_job["ex"], full_job["io"]
    downs = [t for t, c in ex.pen_log if c == PEN_DOWN]
    draws = [t for t, v, w, pen in io.cmds if pen == 1 and v > 0]
    assert downs and draws and min(draws) - min(downs) >= 0.6 - 1e-6


def _at_start_check(ex):
    live = ex.live
    return bool(live and live[1] and live[1][-1].status == "start_check")


def test_start_check_waits_out_a_scan_gap(paper, geo):
    """Dry run 13: scans that stop at the line start must make the robot wait, not abort or
    put the pen down on a stale pose. 1 s without scans at the start: the line finishes and
    the pen goes down only after the fixes are back and agree."""
    sim, loc, io, ex, lid = _one_line(paper, geo)
    state = {}

    def gap(t):
        if "t" not in state and _at_start_check(ex):
            state["t"] = t
            io.faults.drop = [(t, t + 1.0)]
        return None
    io.stop_fn = gap
    r = ex.execute_line(lid)
    assert r["status"] == "done", r
    first = r["start_checks"][0]
    assert first["agreed"] and first["fixes"] >= ex.p.start_fixes
    first_down = next(t for t, c in ex.pen_log if c == PEN_DOWN)
    assert first_down >= state["t"] + 1.0


def test_start_check_reapproaches_after_a_sideways_offset(paper, geo):
    """Dry run 13: a burst of late scans moved the estimate sideways at the end of the
    approach. Here the estimate jumps 2 cm sideways at the line start (over the 10 mm start
    limit) while the robot stands still: back off, approach again (the filter converges
    while it drives), then draw; the line stays inside NV-5."""
    sim, loc, io, ex, lid = _one_line(paper, geo)
    state = {}

    def shove(t):
        if "done" not in state and _at_start_check(ex):
            x, y, th = loc.x
            loc.x = (x - 0.02 * math.sin(th), y + 0.02 * math.cos(th), th)
            state["done"] = True
        return None
    io.stop_fn = shove
    r = ex.execute_line(lid)
    checks = r["start_checks"]
    print(f"\nstart checks: {checks}")
    assert r["status"] == "done", r
    assert len(checks) >= 2 and abs(checks[0]["lateral_mm"]) > 10 and abs(checks[1]["lateral_mm"]) <= 10
    assert r["max_lateral_error_mm"] < 15


def test_start_check_aborts_before_pen_down_when_the_offset_stays(paper, geo):
    sim, loc, io, ex, lid = _one_line(paper, geo)
    ex.p.start_lateral_max_m = 1e-5      # unreachable: every approach "misses"
    r = ex.execute_line(lid)
    assert r["status"] == "aborted" and r["abort_code"] == "start_offset", r
    assert len(r["start_checks"]) == ex.p.start_reapproaches + 1
    assert not any(c == PEN_DOWN for _, c in ex.pen_log)
