"""Tests for the real-world tools: photo extraction, rule entry, randomization, collection.

Claude-written, 2026-11-20. The photo test renders a synthetic photo of a
known drawn line under a known perspective, so the extraction has a known answer.
"""
import json
import math
import os

import numpy as np
import pytest

import collect_runs
import enter_line
import extract_line_photo as X
import make_randomization as mr
from scoring import lines as L, runfolder as rf

MARKS = [{"id": "R1", "x": 0.05, "y": 0.05}, {"id": "R2", "x": 1.95, "y": 0.05},
         {"id": "R3", "x": 1.95, "y": 1.45}, {"id": "R4", "x": 0.05, "y": 1.45}]
LINE = {"id": "L1", "points": [[0.45, 0.45], [1.30, 0.45]], "length_m": 0.85}


def render_photo(h_mm_to_px, shape, bow_mm, offset_mm, start_late_mm, width_mm=0.8):
    """Gray image of one drawn line: y = 450 + offset + bow sin(pi s / len) mm, from x = 450 + late to 1300."""
    hh, ww = shape
    yy, xx = np.mgrid[0:hh, 0:ww].astype(float)
    mm = X.apply_h(np.linalg.inv(h_mm_to_px), np.column_stack([xx.ravel(), yy.ravel()])).reshape(hh, ww, 2)
    x, y = mm[..., 0], mm[..., 1]
    s = np.clip((x - 450.0) / 850.0, 0, 1)
    centre = 450.0 + offset_mm + bow_mm * np.sin(np.pi * s)
    d = np.abs(y - centre)
    inside = (x >= 450.0 + start_late_mm) & (x <= 1300.0)
    ink = np.clip((width_mm / 2 + 0.3 - d) / 0.6, 0, 1) * inside          # soft edge, anti-aliased
    img = 235.0 - 185.0 * ink
    return img + np.random.default_rng(5).normal(0, 3, img.shape)


def test_homography_round_trip():
    src = np.array([[0, 0], [1000, 0], [1000, 800], [0, 800]], float)
    dst = np.array([[100, 900], [1300, 950], [1250, 80], [60, 120]], float)
    h = X.homography(src, dst)
    assert np.allclose(X.apply_h(h, src), dst, atol=1e-6)


def test_photo_extraction_known_line():
    # A tilted camera: 1.3 px/mm with perspective; image y points down, drawing y points up.
    h_true = np.array([[1.30, 0.06, 80.0], [0.03, -1.25, 1990.0], [2e-5, -1.5e-5, 1.0]])
    marks_px = {m["id"]: tuple(X.apply_h(h_true, [[m["x"] * 1000, m["y"] * 1000]])[0]) for m in MARKS}
    corners = X.apply_h(h_true, [[0, 0], [2000, 0], [2000, 1500], [0, 1500]])
    shape = (int(corners[:, 1].max()) + 20, int(corners[:, 0].max()) + 20)
    img = render_photo(h_true, shape, bow_mm=2.0, offset_mm=3.0, start_late_mm=6.0)
    res = X.measure(img, {"lines": [LINE]}, MARKS, marks_px, ["L1"])
    pts = res["lines"][("L1", 0)]
    sc = L.score_line({("L1", 0): pts}, LINE)["segments"][0]
    # Truth: bow 2 mm on 850 mm -> straightness 2*2/pi = 1.27 mm; start 6 mm late and 3 mm left
    # -> start error hypot(6, 3); end 3 mm left -> 3 mm; heading ~0.
    assert sc["straightness_max_mm"] == pytest.approx(4 / math.pi, abs=0.3)
    assert sc["start_error_mm"] == pytest.approx(math.hypot(6, 3), abs=1.0)
    assert sc["end_error_mm"] == pytest.approx(3.0, abs=1.0)
    assert abs(sc["heading_error_deg"]) < 0.05


def test_trilateration_and_mirror_choice():
    marks = {m["id"]: (m["x"], m["y"]) for m in MARKS}
    p = np.array([0.83, 0.61])
    d = {k: float(np.hypot(*(p - np.array(v)))) for k, v in marks.items()}
    assert np.allclose(enter_line.trilaterate(d, marks, (0.8, 0.6)), p, atol=1e-9)
    two = {"R1": d["R1"], "R2": d["R2"]}                  # two marks: the mirror image is at y < 0.05
    assert np.allclose(enter_line.trilaterate(two, marks, (0.8, 0.6)), p, atol=1e-9)


def test_rule_points_offsets():
    pts = enter_line.rule_points(np.array([0.0, 0.0]), np.array([1.0, 0.0]), [0, 1.0, 2.0, 1.0, 0])
    assert pts[2] == pytest.approx([0.5, 0.002])
    smax, _ = L.straightness(pts)
    assert smax > 0


def test_randomization_is_seeded_and_balanced():
    m = rf.load_mission(mr.FIXTURE)
    ids = [ln["id"] for ln in m["lines"]]
    a = mr.run_order(ids, np.random.default_rng(mr.SEED))
    b = mr.run_order(ids, np.random.default_rng(mr.SEED))
    assert a == b
    assert sum(r["localization"] == "map" for r in a) == 5 and sum(r["localization"] == "odom" for r in a) == 5
    t = mr.object_trials(m, np.random.default_rng(mr.SEED))
    main = [x for x in t if not x["spare"]]
    assert sum(x["kind"] == "box" for x in main) == 5 and sum(x["kind"] == "person" for x in main) == 2
    for x in t:
        ln = next(q for q in m["lines"] if q["id"] == x["line_id"])
        p0, p1 = np.array(ln["points"][0]), np.array(ln["points"][-1])
        assert np.allclose(p0 + (p1 - p0) * x["fraction"], [x["x_m"], x["y_m"]], atol=1e-3)
        assert 0.3 <= x["fraction"] <= 0.7


def test_store_refuses_overwrite_and_collect_flags(tmp_path):
    run = rf.create_run("real", "slot01_L1_map", mr.FIXTURE, root=str(tmp_path),
                        extra={"kind": "accuracy", "slot": 1, "line_id": "L1", "localization": "map"})
    pts = np.linspace([0.40, 0.351], [1.60, 0.351], 30)
    row = enter_line.store(run, "L1", 0, 0, "rule", pts, {}, "", False, (1.60, 0.36))
    assert row["passed"] == 1 and row["position_mm"] == pytest.approx(1.0, abs=1e-6)
    assert row["est_end_error_mm"] == pytest.approx(9.0, abs=1e-6)
    with pytest.raises(SystemExit):
        enter_line.store(run, "L1", 0, 0, "rule", pts, {}, "", False)
    rf.update_run_json(run, status="completed")
    bad = rf.create_run("real", "slot02_L2_odom", mr.FIXTURE, root=str(tmp_path),
                        extra={"kind": "accuracy", "slot": 2, "line_id": "L2", "localization": "odom"})
    rf.update_run_json(bad, status="scrapped", scrap_reason="pen skipped")
    lines, trials = collect_runs.collect(str(tmp_path))
    flags = {r["slot"]: r["flag"] for r in lines}
    assert flags == {1: "", 2: "scrapped"}
    assert os.path.exists(os.path.join(run, "reference_marks.json"))
    assert json.load(open(os.path.join(run, "run.json")))["status"] == "completed"
