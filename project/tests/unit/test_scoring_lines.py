"""Known-answer tests for scoring.lines (AC-1..AC-3). Claude-written, 2026-11-20."""
import json
import math
import os

import numpy as np
import pytest

from scoring import lines

FIX = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "fixtures")


def straight(p0, p1, n=201):
    return np.linspace(p0, p1, n)


def test_perfect_line_scores_zero():
    pts = straight([0, 0], [1, 0])
    s = lines.score_segment(pts, [0, 0], [1, 0], "L1")
    assert s.straightness_max_mm == pytest.approx(0, abs=1e-9)
    assert s.position_error_mm == pytest.approx(0, abs=1e-9)
    assert s.heading_error_deg == pytest.approx(0, abs=1e-9)
    assert s.line_passed


def test_lateral_offset_does_not_count_as_straightness():
    # Drawn 5 mm to the left of the plan: straight, but both ends 5 mm off.
    pts = straight([0, 0.005], [1, 0.005])
    s = lines.score_segment(pts, [0, 0], [1, 0])
    assert s.straightness_max_mm == pytest.approx(0, abs=1e-9)
    assert s.start_error_mm == pytest.approx(5.0)
    assert s.end_error_mm == pytest.approx(5.0)
    assert s.lateral_offset_mm == pytest.approx(5.0)


def test_sine_bow_known_straightness():
    # y = A sin(pi x) on [0, 1]: best-fit line is y = c (mean 2A/pi), so the
    # largest deviation is max(A - 2A/pi, 2A/pi) = 2A/pi for A > 0.
    a = 0.004
    x = np.linspace(0, 1, 4001)
    pts = np.column_stack([x, a * np.sin(np.pi * x)])
    smax, srms = lines.straightness(pts)
    assert smax == pytest.approx(2 * a / math.pi, rel=1e-3)
    # RMS about the mean of a half sine: A * sqrt(1/2 - 4/pi^2)
    assert srms == pytest.approx(a * math.sqrt(0.5 - 4 / math.pi ** 2), rel=1e-3)


def test_single_bump_straightness():
    # Points on y = 0 except one point at +3 mm among 3 points total.
    pts = np.array([[0, 0], [0.5, 0.003], [1.0, 0.0]])
    smax, _ = lines.straightness(pts)
    # Best fit is y = 1 mm (horizontal): max deviation is 2 mm.
    assert smax == pytest.approx(0.002, rel=1e-6)


def test_heading_known_angle_and_sign():
    ang = math.radians(0.8)
    pts = straight([0, 0], [math.cos(ang), math.sin(ang)])
    s = lines.score_segment(pts, [0, 0], [1, 0])
    assert s.heading_error_deg == pytest.approx(0.8, abs=1e-9)
    pts = straight([0, 0], [math.cos(-ang), math.sin(-ang)])
    assert lines.score_segment(pts, [0, 0], [1, 0]).heading_error_deg == pytest.approx(-0.8, abs=1e-9)


def test_heading_independent_of_drawing_direction():
    pts = straight([1, 0], [0, 0.01])   # drawn backwards
    s = lines.score_segment(pts, [0, 0], [1, 0])
    assert abs(s.heading_error_deg) == pytest.approx(math.degrees(math.atan2(0.01, 1)), abs=1e-9)
    assert s.end_error_mm == pytest.approx(0.0, abs=1e-9)
    assert s.start_error_mm == pytest.approx(10.0)


def test_endpoint_overshoot_and_short():
    pts = straight([0.012, 0], [1.025, 0])   # starts 12 mm late, overshoots 25 mm
    s = lines.score_segment(pts, [0, 0], [1, 0])
    assert s.start_error_mm == pytest.approx(12.0)
    assert s.end_error_mm == pytest.approx(25.0)
    assert s.position_error_mm == pytest.approx(25.0)
    assert not s.passed["position_mm"]


def test_d1_thresholds_pass_and_target():
    a = 0.002 * math.pi / 2      # straightness 2.0 mm: passes (<= 3) but misses the 1.5 mm target
    x = np.linspace(0, 1, 2001)
    pts = np.column_stack([x, a * np.sin(np.pi * x)])
    s = lines.score_segment(pts, [0, a * 2 / math.pi], [1, a * 2 / math.pi])
    assert s.straightness_max_mm == pytest.approx(2.0, rel=1e-3)
    assert s.passed["straightness_mm"] and not s.on_target["straightness_mm"]


def test_straightness_exactly_at_threshold_passes():
    assert lines.PASS == {"straightness_mm": 3.0, "position_mm": 20.0, "heading_deg": 1.0}
    assert lines.TARGET == {"straightness_mm": 1.5, "position_mm": 10.0, "heading_deg": 0.5}


def test_heading_fail_over_one_degree():
    ang = math.radians(1.2)
    pts = straight([0, 0], [0.5 * math.cos(ang), 0.5 * math.sin(ang)])
    s = lines.score_segment(pts, [0, 0], [0.5, 0])
    assert not s.passed["heading_deg"]
    assert not s.line_passed


def test_short_line_ac1_not_applicable():
    x = np.linspace(0, 0.3, 301)
    pts = np.column_stack([x, 0.01 * np.sin(np.pi * x / 0.3)])   # 6+ mm bow on a 0.3 m line
    s = lines.score_segment(pts, [0, 0], [0.3, 0])
    assert not s.ac1_applicable
    assert s.passed["straightness_mm"]          # AC-1 does not apply below 0.5 m


def test_undrawn_segment_fails():
    s = lines.score_segment(np.zeros((0, 2)), [0, 0], [1, 0])
    assert not s.drawn and not s.line_passed


def test_noise_rms_matches_sigma():
    rng = np.random.default_rng(3)
    x = np.linspace(0, 1, 20000)
    sigma = 0.0005
    pts = np.column_stack([x, rng.normal(0, sigma, x.size)])
    _, rms = lines.straightness(pts)
    assert rms == pytest.approx(sigma, rel=0.03)


def test_split_strokes_by_pen_and_jump():
    a = straight([0, 0], [0.5, 0], 51)
    b = straight([0, 0.3], [0.5, 0.3], 51)
    trace = np.vstack([a, b])
    assert len(lines.split_strokes(trace)) == 2            # jump of 0.3 m splits
    down = np.ones(len(trace), bool)
    down[20:25] = False
    assert len(lines.split_strokes(trace, down)) == 3      # pen lift splits too


def test_score_trace_full_mission_and_stray():
    m = json.load(open(os.path.join(FIX, "mission_paper_test.json")))
    parts = [straight(ln["points"][0], ln["points"][1], 300) for ln in m["lines"]]
    stray = straight([0.6, 0.55], [0.7, 0.55], 20)          # 20 cm from L1 and L2
    trace = np.vstack(parts + [stray])
    down = np.ones(len(trace), bool)
    res = lines.score_trace(trace, m, down)
    assert all(r["passed"] for r in res["lines"])
    assert res["stray_strokes"] == 1
    assert not res["all_passed"]                            # stray ink fails the run


def test_polyline_scored_per_segment():
    line = {"id": "P1", "points": [[0, 0], [1, 0], [1, 1]]}
    a = straight([0, 0], [1, 0])
    b = straight([1, 0], [1, 1])
    drawn = {("P1", 0): a, ("P1", 1): b + [0.0, 0.0]}
    r = lines.score_line(drawn, line)
    assert r["passed"] and len(r["segments"]) == 2
    drawn[("P1", 1)] = b + [0.03, 0.0]                      # second leg 30 mm off
    r = lines.score_line(drawn, line)
    assert not r["passed"]
    assert r["worst"]["position_error_mm"] == pytest.approx(30.0)


def test_line_ids_column_groups_points():
    m = {"lines": [{"id": "A", "points": [[0, 0], [1, 0]]}, {"id": "B", "points": [[0, 0.004], [1, 0.004]]}]}
    a = straight([0, 0], [1, 0], 200)
    b = straight([0, 0.004], [1, 0.004], 200)
    res = lines.score_trace(np.vstack([a, b]), m, line_ids=["A"] * 200 + ["B"] * 200)
    assert all(r["passed"] for r in res["lines"])
    assert res["lines"][1]["worst"]["position_error_mm"] == pytest.approx(0, abs=1e-9)
