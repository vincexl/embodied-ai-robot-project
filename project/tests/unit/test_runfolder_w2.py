"""Run folders written in W2's ground-truth format score the same. Claude-written, 2026-11-21."""
import json
import os

import numpy as np
import pytest

from scoring import runfolder as rf
from scoring.score_run import score_run

FIX = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "fixtures", "mission_paper_test.json")


def test_w2_ground_truth_csv_is_read_and_scored(tmp_path):
    run = rf.create_run("sim", "w2fmt", FIX, root=str(tmp_path))
    m = rf.read_mission(run)
    ln = m["lines"][0]                                   # L1 along +x at y = 0.35
    (x0, y0), (x1, _) = ln["points"]
    rows = []
    t = 0.0
    for x in np.arange(x0 - 0.05, x1 + 0.05, 0.001):    # 50 Hz at 0.05 m/s
        down = x0 <= x <= x1
        rows.append([f"{1.7e9 + t:.3f}", f"{t:.3f}", f"{x + 0.08:.5f}", f"{y0:.5f}", "0.0",
                     f"{x:.5f}", f"{y0 + 0.001:.5f}", 1 if down else 0])
        t += 0.02
    rf.write_csv(os.path.join(run, rf.W2_TRUTH), ["t_wall", "t_sim", "x", "y", "yaw", "pen_x", "pen_y", "pen_state"], rows)
    gt = rf.read_gt_pose(run)
    assert gt.shape[1] == 4 and gt[0, 0] == 0.0           # sim clock, not wall clock
    xy, tt, down, ids = rf.read_pen_trace(run)
    assert down.sum() > 0 and ids is None
    out = score_run(run)
    l1 = out["lines"]["lines"][0]
    assert l1["passed"] and l1["worst"]["position_error_mm"] == pytest.approx(1.0, abs=0.6)
    assert out["draw_speed"]["median_m_s"] == pytest.approx(0.05, rel=0.01)
    json.load(open(os.path.join(run, rf.SCORE)))
