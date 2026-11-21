"""Checks shared by the scenarios, computed only from the run folder.

Claude-written, 2026-11-20.
"""
from __future__ import annotations

import os

import numpy as np

from scoring import joblog, motion, runfolder as rf

FOOT_R = 0.13     # footprint circle for clearance checks; W2's footprint polygon may replace it


def events(run: str) -> list[dict]:
    """Job-log events with "t" on the run's clock (W5 logs wall time; mapped to sim time)."""
    ev = joblog.read_job_log(os.path.join(run, rf.JOB_LOG))
    wall = [i for i, e in enumerate(ev) if "t" not in e and "t_wall" in e]
    if wall:
        ts = rf.wall_to_sim(run, [ev[i]["t_wall"] for i in wall])
        for i, t in zip(wall, ts):
            ev[i]["t"] = float(t)
    return ev


def replan_after(evts: list[dict], i: int) -> int | None:
    """Index of the replan after event i: a "replan" event, or a new "plan" (W5 re-plans)."""
    return next((k for k in range(i + 1, len(evts)) if evts[k]["event"] in ("replan", "plan")), None)


def injection_time(run: str, kind: str) -> float | None:
    """When the runner injected a fault ("lidar_dropout", "false_update"), on the run's clock."""
    for rec in rf.read_jsonl(os.path.join(run, "events/injections.jsonl")):
        if rec.get("kind") == kind:
            if "t_sim" in rec:
                return float(rec["t_sim"])
            return float(rf.wall_to_sim(run, [rec["t"]])[0])
    return None


def gt_pose(run: str) -> np.ndarray:
    return rf.read_gt_pose(run)


def pen_trace(run: str):
    xy, t, down, ids = rf.read_pen_trace(run)
    return t, down


def speed_at(gt: np.ndarray, t0: float, t1: float) -> float:
    """Largest axle speed between t0 and t1 (m/s)."""
    sel = (gt[:, 0] >= t0) & (gt[:, 0] <= t1)
    g = gt[sel]
    if len(g) < 2:
        return 0.0
    v = np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])) / np.maximum(np.diff(g[:, 0]), 1e-9)
    return float(v.max())


def first_motion_after(gt: np.ndarray, t0: float, v_min: float = 0.01,
                       w_min: float = 0.05) -> float | None:
    """First time after t0 the robot drives or turns in place."""
    g = gt[gt[:, 0] > t0]
    if len(g) < 2:
        return None
    dt = np.maximum(np.diff(g[:, 0]), 1e-9)
    v = np.hypot(np.diff(g[:, 1]), np.diff(g[:, 2])) / dt
    w = np.abs(np.diff(np.unwrap(g[:, 3]))) / dt
    idx = np.nonzero((v > v_min) | (w > w_min))[0]
    return float(g[idx[0], 0]) if idx.size else None


def pen_down_between(run: str, t0: float, t1: float) -> bool:
    t, down = pen_trace(run)
    sel = (t > t0) & (t <= t1)
    return bool(np.any(down[sel]))


def object_tracks(run: str) -> dict:
    """True object positions from ground_truth/objects.csv: id -> (t, x, y, radius)."""
    rows = rf.read_csv_rows(os.path.join(run, "ground_truth/objects.csv"))
    out: dict = {}
    for r in rows:
        out.setdefault(r["id"], []).append([float(r["t"]), float(r["x"]), float(r["y"]), float(r["radius_m"])])
    return {k: np.array(v) for k, v in out.items()}


def min_clearance(run: str, t0: float = -1e18, t1: float = 1e18) -> float:
    """Smallest footprint-to-object distance between t0 and t1 (SF-4), from true positions."""
    gt = gt_pose(run)
    gt = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]
    best = np.inf
    for tr in object_tracks(run).values():
        ox = np.interp(gt[:, 0], tr[:, 0], tr[:, 1], left=np.nan, right=np.nan)
        oy = np.interp(gt[:, 0], tr[:, 0], tr[:, 2], left=np.nan, right=np.nan)
        d = np.hypot(gt[:, 1] - ox, gt[:, 2] - oy) - tr[0, 3] - FOOT_R
        if np.any(np.isfinite(d)):
            best = min(best, float(np.nanmin(d)))
    return best


def first(evts: list[dict], **match) -> int | None:
    for i, e in enumerate(evts):
        if all(e.get(k) == v for k, v in match.items()):
            return i
    return None


def resend_and_turns(run: str) -> dict:
    cmds = rf.read_csv_array(os.path.join(run, rf.PEN_CMD), ["t", "cmd"])
    t, down = pen_trace(run)
    return {"pen_resend": motion.pen_down_resend(cmds),
            "turns": motion.turns_with_pen_down(gt_pose(run), t, down)}
