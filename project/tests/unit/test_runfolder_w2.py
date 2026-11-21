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


def test_w2_stroke_file_beside_truth_is_not_read_as_w6_trace(tmp_path):
    """W2 also writes ground_truth/pen_trace.csv (stroke, t_wall, x, y, t_sim) with no "t"
    column; the reader must keep using the 50 Hz truth file. W7 integration, 2026-11-21."""
    run = rf.create_run("sim", "w2pen", FIX, root=str(tmp_path))
    rows = [[f"{1.7e9 + i * 0.02:.3f}", f"{i * 0.02:.3f}", "0.5", "0.35", "0.0", f"{0.6 + i * 0.001:.5f}",
             "0.35", 1 if 10 <= i < 90 else 0] for i in range(100)]
    rf.write_csv(os.path.join(run, rf.W2_TRUTH), ["t_wall", "t_sim", "x", "y", "yaw", "pen_x", "pen_y", "pen_state"], rows)
    rf.write_csv(os.path.join(run, rf.GT_PEN), ["stroke", "t_wall", "x", "y", "t_sim"],
                 [[1, f"{1.7e9 + 0.2:.3f}", "0.61", "0.35", "0.2"]])
    xy, t, down, ids = rf.read_pen_trace(run)
    assert len(t) == 100 and down.sum() == 80 and t[0] == 0.0
