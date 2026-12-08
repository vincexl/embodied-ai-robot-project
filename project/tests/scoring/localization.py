"""Localization error against ground truth (LC-6, AC-5) and update gaps (LC-4).

Claude-written, 2026-11-20.

Poses are arrays with columns t (s), x (m), y (m), yaw (rad), in the drawing
frame. Ground truth is Gazebo's true pose in sim; on the real robot only the
measured end points exist, so AC-5 uses endpoint_estimate_error().
"""
from __future__ import annotations

import math

import numpy as np

LC6_MEDIAN_M = 0.01     # LC-6: 1 cm median
LC6_P95_M = 0.02        # LC-6: 2 cm 95th percentile
LC4_MAX_GAP_S = 1.5     # LC-4: no silent stretch longer than 1.5 s while moving (1.0 s before 2026-11-27)
AC5_END_M = 0.02        # AC-5: end-point estimate within 2 cm of the tape
MOVING_SPEED_M_S = 0.01  # slower than this counts as standing still
EPS = 1e-9              # so a value exactly at a threshold passes despite rounding


def interpolate_pose(gt: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Ground-truth pose at times t (linear; yaw unwrapped first so it does not jump at +-pi)."""
    gt = np.asarray(gt, float)
    yaw = np.unwrap(gt[:, 3])
    x = np.interp(t, gt[:, 0], gt[:, 1])
    y = np.interp(t, gt[:, 0], gt[:, 2])
    th = np.interp(t, gt[:, 0], yaw)
    return np.column_stack([t, x, y, th])


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def pose_errors(est: np.ndarray, gt: np.ndarray, mask_intervals: list | None = None) -> dict:
    """Position and heading error of each estimate sample against interpolated ground truth.

    mask_intervals: optional [(t0, t1), ...]; only samples inside them count
    (for LC-6: the times the pen is down, i.e. along the lines)."""
    est = np.asarray(est, float)
    inside = (est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])
    if mask_intervals is not None:
        sel = np.zeros(len(est), bool)
        for t0, t1 in mask_intervals:
            sel |= (est[:, 0] >= t0) & (est[:, 0] <= t1)
        inside &= sel
    e = est[inside]
    if e.shape[0] == 0:
        return {"n": 0, "median_m": math.nan, "p95_m": math.nan, "max_m": math.nan,
                "heading_median_deg": math.nan, "heading_p95_deg": math.nan, "lc6_passed": False}
    g = interpolate_pose(gt, e[:, 0])
    d = np.hypot(e[:, 1] - g[:, 1], e[:, 2] - g[:, 2])
    h = np.degrees(np.abs(wrap(e[:, 3] - g[:, 3])))
    med, p95 = float(np.median(d)), float(np.percentile(d, 95))
    return {"n": int(d.size), "median_m": med, "p95_m": p95, "max_m": float(d.max()),
            "heading_median_deg": float(np.median(h)), "heading_p95_deg": float(np.percentile(h, 95)),
            "lc6_passed": bool(med <= LC6_MEDIAN_M + EPS and p95 <= LC6_P95_M + EPS)}


def moving_intervals(gt: np.ndarray, speed_m_s: float = MOVING_SPEED_M_S,
                     yaw_rate: float = 0.05) -> list[tuple[float, float]]:
    """Intervals where the robot moves (translates or turns), from a pose series."""
    gt = np.asarray(gt, float)
    dt = np.diff(gt[:, 0])
    dt[dt <= 0] = np.nan
    v = np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / dt
    w = np.abs(np.diff(np.unwrap(gt[:, 3]))) / dt
    mov = (np.nan_to_num(v) > speed_m_s) | (np.nan_to_num(w) > yaw_rate)
    out, start = [], None
    for i, m in enumerate(mov):
        if m and start is None:
            start = gt[i, 0]
        if not m and start is not None:
            out.append((float(start), float(gt[i, 0])))
            start = None
    if start is not None:
        out.append((float(start), float(gt[-1, 0])))
    return out


def update_gaps(update_times, intervals: list[tuple[float, float]],
                max_gap_s: float = LC4_MAX_GAP_S) -> dict:
    """Longest stretch without an accepted localizer update, inside the given intervals.

    The edges count: if the robot starts moving at t0 and the first update is
    at t0 + 1.5 s, that is a 1.5 s gap."""
    ut = np.sort(np.asarray(update_times, float))
    gaps, all_max, rate = [], 0.0, []
    for t0, t1 in intervals:
        inside = ut[(ut >= t0) & (ut <= t1)]
        edges = np.concatenate([[t0], inside, [t1]])
        d = np.diff(edges)
        if d.size:
            all_max = max(all_max, float(d.max()))
        for k in np.nonzero(d > max_gap_s + EPS)[0]:
            gaps.append({"from_s": float(edges[k]), "to_s": float(edges[k + 1]), "length_s": float(d[k])})
        if t1 > t0:
            rate.append(inside.size / (t1 - t0))
    return {"max_gap_s": all_max, "gaps_over_limit": gaps, "n_over_limit": len(gaps),
            "mean_rate_hz": float(np.mean(rate)) if rate else math.nan,
            "lc4_passed": len(gaps) == 0}


def endpoint_estimate_error(est_xy, measured_xy) -> dict:
    """AC-5: the localizer's pen-tip end point versus the measured (tape) end point."""
    d = float(np.hypot(est_xy[0] - measured_xy[0], est_xy[1] - measured_xy[1]))
    return {"error_m": d, "ac5_passed": bool(d <= AC5_END_M + EPS)}


def pen_tip_from_pose(pose: np.ndarray, offset_xy=(-0.08, 0.0)) -> np.ndarray:
    """Pen-tip positions from axle-center poses (offset in base_link, meters)."""
    pose = np.asarray(pose, float)
    c, s = np.cos(pose[:, 3]), np.sin(pose[:, 3])
    ox, oy = offset_xy
    return np.column_stack([pose[:, 1] + c * ox - s * oy, pose[:, 2] + s * ox + c * oy])
