#!/usr/bin/env python3
"""Score one run folder and write scores/score.json.

Claude-written, 2026-11-20.

Sim runs: the pen trace (ground_truth/pen_trace.csv) is scored against
mission.json (AC-1..AC-3), the estimate against Gazebo truth along the lines
(LC-6), localizer update gaps while moving (LC-4), pen and motion checks
(PL-2, PL-3, NV-4) and the job log (AC-6, EV-4). Real runs: the measured lines
(measured/lines.csv, written by experiments/real_world/enter_line.py) are
scored the same way; there is no full ground-truth pose.

    python3 score_run.py <run folder>
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scoring import joblog, lines, localization, motion, runfolder as rf  # noqa: E402


def pen_down_intervals(t: np.ndarray, down: np.ndarray, max_gap_s: float = 0.25) -> list[tuple[float, float]]:
    """Time intervals with the pen down; a gap in the samples ends an interval."""
    out, start, prev = [], None, None
    for ti, d in zip(t, down):
        if start is not None and (not d or ti - prev > max_gap_s):
            out.append((float(start), float(prev)))
            start = None
        if d and start is None:
            start = ti
        prev = ti
    if start is not None:
        out.append((float(start), float(prev)))
    return out


def score_sim(run: str, mission: dict) -> dict:
    xy, t, down, ids = rf.read_pen_trace(run)
    out: dict = {"lines": lines.score_trace(xy, mission, down, t, ids) if len(xy) else
                 {"lines": [], "all_passed": False, "stray_strokes": 0, "note": "no pen trace"}}
    gt = rf.read_gt_pose(run)
    est = rf.read_csv_array(os.path.join(run, rf.EST_POSE), ["t", "x", "y", "yaw"])
    upd = rf.read_csv_array(os.path.join(run, rf.EST_UPDATES), ["t", "accepted"])
    if len(gt) and len(est):
        out["localization_along_lines"] = localization.pose_errors(est, gt, pen_down_intervals(t, down))
        out["localization_all"] = localization.pose_errors(est, gt)
    if len(gt) and len(upd):
        accepted = upd[upd[:, 1] == 1, 0]
        out["update_gaps"] = localization.update_gaps(accepted, localization.moving_intervals(gt))
        out["updates_rejected"] = int(np.sum(upd[:, 1] == 0))
    cmds = rf.read_csv_array(os.path.join(run, rf.PEN_CMD), ["t", "cmd"])
    if len(cmds):
        out["pen_resend"] = motion.pen_down_resend(cmds)
    if len(gt) and len(t):
        out["turns"] = motion.turns_with_pen_down(gt, t, down)
        out["draw_speed"] = motion.drawing_speed(gt, t, down)
    return out


def score_real(run: str, mission: dict) -> dict:
    """Score the measured lines (latest measurement of each line, repeat index ignored)."""
    rows = rf.read_csv_rows(os.path.join(run, rf.MEASURED))
    by_line = {ln["id"]: ln for ln in mission["lines"]}
    res = []
    for r in rows:
        pts = np.array(json.loads(r["points_m"]))
        ln = by_line[r["line_id"]]
        seg = int(r.get("segment") or 0)
        sc = lines.score_line({(ln["id"], seg): pts}, ln)
        sc["repeat"] = int(r.get("repeat") or 0)
        sc["method"] = r.get("method", "")
        res.append(sc)
    return {"lines": {"lines": res, "all_passed": bool(res) and all(x["passed"] for x in res)}}


def score_run(run: str) -> dict:
    info = rf.read_run_json(run)
    mission = rf.read_mission(run)
    out = score_sim(run, mission) if info["mode"] == "sim" else score_real(run, mission)
    events = joblog.read_job_log(os.path.join(run, rf.JOB_LOG))
    if events:
        out["agent"] = joblog.behaviour_metrics(events)
    out["run_id"] = info["run_id"]
    out["mode"] = info["mode"]
    path = os.path.join(run, rf.SCORE)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fh:
        json.dump(_strict(out), fh, indent=2, default=_json_default)
    return out


def _strict(o):
    """NaN -> null, so score.json is strict JSON."""
    if isinstance(o, dict):
        return {k: _strict(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_strict(v) for v in o]
    if isinstance(o, (float, np.floating)) and not math.isfinite(float(o)):
        return None
    return o


def _json_default(o):
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.bool_):
        return bool(o)
    if isinstance(o, float) and math.isnan(o):
        return None
    raise TypeError(type(o))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    args = ap.parse_args()
    out = score_run(args.run)
    for ln in out["lines"]["lines"]:
        w = ln["worst"]
        print(f"{ln['line_id']:6} {'PASS' if ln['passed'] else 'FAIL'}  straight {w['straightness_max_mm']:.2f} mm  "
              f"position {w['position_error_mm']:.1f} mm  heading {w['heading_error_deg']:.2f} deg")
    if "localization_along_lines" in out:
        loc = out["localization_along_lines"]
        print(f"localization along lines: median {loc['median_m'] * 100:.2f} cm, p95 {loc['p95_m'] * 100:.2f} cm")
    if "update_gaps" in out:
        print(f"longest update gap while moving: {out['update_gaps']['max_gap_s']:.2f} s")


if __name__ == "__main__":
    main()
