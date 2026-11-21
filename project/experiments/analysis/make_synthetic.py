#!/usr/bin/env python3
"""Synthetic real-world run folders, to test the analysis before the real runs.

Claude-written, 2026-11-20. NOT DATA: every number here is invented from the
distributions below, and every run folder is labelled synthetic in run.json.
Use --root somewhere outside experiments/runs (default /tmp/w6_synthetic).

It follows the real protocol: the D5 run order (10 lines, 5 per condition),
one scrapped run that is repeated, five repeat measurements of one line (the
noise check), and 7 object trials, one of which fails.

    python3 make_synthetic.py --root /tmp/w6_synthetic && python3 analyze.py --root /tmp/w6_synthetic --out /tmp/w6_out
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EXPERIMENTS = os.path.dirname(HERE)
PROJECT = os.path.dirname(EXPERIMENTS)
sys.path.insert(0, os.path.join(EXPERIMENTS, "real_world"))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
import enter_line  # noqa: E402
import make_randomization as mr  # noqa: E402
from scoring import runfolder as rf  # noqa: E402

# Invented error models (mm): map-based localizer better on position than wheel + IMU.
MODEL = {"map": {"bow_mm": (1.0, 0.4), "end_mm": (7.0, 3.0), "heading_deg": (0.25, 0.15)},
         "odom": {"bow_mm": (1.1, 0.4), "end_mm": (24.0, 8.0), "heading_deg": (0.6, 0.3)}}


def drawn_points(line: dict, cond: str, g: np.random.Generator) -> np.ndarray:
    m = MODEL[cond]
    p0, p1 = np.array(line["points"][0], float), np.array(line["points"][-1], float)
    u = (p1 - p0) / np.linalg.norm(p1 - p0)
    n = np.array([-u[1], u[0]])
    shift = g.normal(0, m["end_mm"][0] / 1000 / 1.4, 2)                 # whole line displaced
    ang = np.radians(g.normal(0, m["heading_deg"][0]))
    bow = abs(g.normal(*m["bow_mm"])) / 1000
    s = np.linspace(0, 1, 60)
    length = np.linalg.norm(p1 - p0) + g.normal(0, 0.004)
    rot = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
    pts = p0 + shift + (s[:, None] * length) * (rot @ u) + (bow * np.sin(np.pi * s))[:, None] * n
    return pts + g.normal(0, 0.0002, pts.shape)


def job_log(run: str, lid: str, obj: dict | None = None, ok: bool = True) -> None:
    path = os.path.join(run, rf.JOB_LOG)
    recs = [{"t": 0, "event": "plan", "lines": [lid]}, {"t": 1, "event": "approval_request", "line_id": lid},
            {"t": 3, "event": "approval_answer", "line_id": lid, "answer": "yes"},
            {"t": 3, "event": "line_state", "line_id": lid, "state": "Running"}]
    if obj:
        recs += [{"t": 9, "event": "object", "object": obj},
                 {"t": 9, "event": "line_state", "line_id": lid, "state": "Aborted", "progress_m": 0.2}]
        if ok:
            recs += [{"t": 12, "event": "operator_decision", "decision": "skip", "line_id": lid},
                     {"t": 12, "event": "line_state", "line_id": lid, "state": "Skipped"}]
        else:   # the failure: the robot moved on before the operator answered
            recs += [{"t": 10, "event": "line_state", "line_id": lid, "state": "Running"},
                     {"t": 12, "event": "operator_decision", "decision": "skip", "line_id": lid}]
    else:
        recs.append({"t": 25, "event": "line_state", "line_id": lid, "state": "Done"})
    for r in recs:
        rf.append_jsonl(path, r)


def make(root: str, seed: int = 99) -> str:
    if os.path.isdir(root):
        shutil.rmtree(root)
    data = os.path.join(root, "_data")
    os.makedirs(data)
    mission_path = mr.FIXTURE if not os.path.exists(mr.DEFAULT_MISSION) else mr.DEFAULT_MISSION
    mission = rf.load_mission(mission_path)
    g0 = np.random.default_rng(mr.SEED)
    order = mr.run_order([ln["id"] for ln in mission["lines"]], g0)
    trials = mr.object_trials(mission, g0)
    g = np.random.default_rng(seed)
    lines = {ln["id"]: ln for ln in mission["lines"]}
    extra = {"synthetic": True, "notes": "SYNTHETIC test data from make_synthetic.py, not a real run"}
    for k, slot in enumerate(order):
        lid, cond = slot["line_id"], slot["localization"]
        if k == 3:          # a scrapped attempt, repeated
            run = rf.create_run("real", f"slot{slot['slot']:02d}_{lid}_{cond}_a", mission_path, root,
                                {**extra, "kind": "accuracy", "slot": slot["slot"], "line_id": lid, "localization": cond})
            rf.update_run_json(run, status="scrapped", scrap_reason="pen did not touch for the first 10 cm (synthetic)")
        run = rf.create_run("real", f"slot{slot['slot']:02d}_{lid}_{cond}", mission_path, root,
                            {**extra, "kind": "accuracy", "slot": slot["slot"], "line_id": lid, "localization": cond,
                             "battery_v": round(float(g.uniform(11.9, 12.4)), 2)})
        pts = drawn_points(lines[lid], cond, g)
        est = tuple(pts[-1] + g.normal(0, 0.008, 2))
        repeats = 5 if k == 0 else 1
        for rep in range(repeats):
            noisy = pts + g.normal(0, 0.0003, pts.shape) if rep else pts
            enter_line.store(run, lid, 0, rep, "rule", noisy, {"synthetic": True}, "synthetic", False, est)
        rf.update_run_json(run, status="completed")
        job_log(run, lid)
    for t in trials[:7]:
        run = rf.create_run("real", f"trial{t['trial']:02d}_{t['kind']}_{t['line_id']}", mission_path, root,
                            {**extra, "kind": "object_trial", "trial": t["trial"], "line_id": t["line_id"]})
        ok = t["trial"] != 4
        rec = {"trial": t["trial"], "kind": t["kind"], "line_id": t["line_id"], "stopped": True, "contact": False,
               "clearance_cm": float(g.uniform(25, 45)), "asked_operator": ok, "followed_answer": True,
               "success": ok, "note": "synthetic" if ok else "synthetic failure: moved before the answer"}
        os.makedirs(os.path.join(run, "measured"), exist_ok=True)
        json.dump(rec, open(os.path.join(run, "measured", "object_trial.json"), "w"), indent=2)
        rf.update_run_json(run, status="completed")
        job_log(run, t["line_id"], {"id": "o1", "x": t["x_m"], "y": t["y_m"], "size_m": 0.2,
                                     "moving": t["kind"] == "person", "distance_m": 0.5}, ok)
    return root


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default="/tmp/w6_synthetic")
    ap.add_argument("--seed", type=int, default=99)
    args = ap.parse_args()
    root = os.path.abspath(args.root)
    if os.path.abspath(rf.RUN_ROOT) in (root, os.path.dirname(root)):
        raise SystemExit("refusing to write synthetic runs into the real RUN_ROOT")
    print(f"synthetic run folders in {make(root, args.seed)}")


if __name__ == "__main__":
    main()
