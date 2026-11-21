"""Pen and motion checks from run-folder logs (PL-2, PL-3, NV-4, SF-4).

Claude-written, 2026-11-20.
"""
from __future__ import annotations

import math

import numpy as np

PEN_RESEND_S = 1.0          # PL-2: pen-down resent at least once a second
TURN_RATE_RAD_S = 0.3       # faster than this with the pen down counts as a turn (PL-3)
DRAW_SPEED_M_S = 0.05       # NV-4 default drawing speed
DRAW_SPEED_TOL = 0.5        # accepted relative deviation of the median drawing speed
SF4_MARGIN_M = 0.20         # SF-4: footprint-to-object clearance


def pen_down_resend(cmds: np.ndarray) -> dict:
    """Longest interval between pen-down commands while the pen is meant to be down.

    cmds: N x 2 array (t, cmd), cmd 0 up, 1 down, 2 home. A stretch of pen-down
    commands ends at the next up or home command."""
    cmds = np.asarray(cmds, float).reshape(-1, 2)
    worst, last_down = 0.0, None
    for t, c in cmds:
        if c == 1:
            if last_down is not None:
                worst = max(worst, t - last_down)
            last_down = t
        else:
            if last_down is not None:
                worst = max(worst, t - last_down)
            last_down = None
    return {"max_interval_s": float(worst), "pl2_passed": bool(worst <= PEN_RESEND_S + 0.05)}


PEN_HOLD_S = 0.25           # a pen sample says nothing about times later than this


def pen_state_at(times: np.ndarray, pen_t: np.ndarray, pen_down: np.ndarray,
                 hold_s: float = PEN_HOLD_S) -> np.ndarray:
    """Pen state (bool) at each time from the latest trace sample no older than hold_s.

    Works whether the logger writes pen-up rows or only pen-down points."""
    pen_t = np.asarray(pen_t, float)
    idx = np.searchsorted(pen_t, times, side="right") - 1
    out = np.zeros(len(times), bool)
    ok = idx >= 0
    fresh = np.zeros(len(times), bool)
    fresh[ok] = (np.asarray(times)[ok] - pen_t[idx[ok]]) <= hold_s
    out[ok & fresh] = np.asarray(pen_down, bool)[idx[ok & fresh]]
    return out


def turns_with_pen_down(gt: np.ndarray, pen_t, pen_down) -> dict:
    """PL-3 / G3: the pen must be up for every turn."""
    gt = np.asarray(gt, float)
    dt = np.diff(gt[:, 0])
    w = np.abs(np.diff(np.unwrap(gt[:, 3]))) / np.where(dt > 0, dt, np.nan)
    down = pen_state_at(gt[1:, 0], np.asarray(pen_t, float), pen_down)
    bad = np.nan_to_num(w) > TURN_RATE_RAD_S
    n = int(np.sum(bad & down))
    return {"samples_turning_pen_down": n, "pl3_turn_passed": n == 0}


def drawing_speed(gt: np.ndarray, pen_t, pen_down) -> dict:
    """NV-4: median axle speed while the pen is down."""
    gt = np.asarray(gt, float)
    dt = np.diff(gt[:, 0])
    v = np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / np.where(dt > 0, dt, np.nan)
    down = pen_state_at(gt[1:, 0], np.asarray(pen_t, float), pen_down)
    vd = v[down & np.isfinite(v)]
    if vd.size == 0:
        return {"median_m_s": math.nan, "nv4_passed": False}
    med = float(np.median(vd))
    return {"median_m_s": med,
            "nv4_passed": bool(abs(med - DRAW_SPEED_M_S) <= DRAW_SPEED_TOL * DRAW_SPEED_M_S)}


def footprint_clearance(gt: np.ndarray, obj_xy, obj_radius_m: float,
                        footprint_radius_m: float = 0.13) -> float:
    """Smallest distance between a circle around the robot and a round object (m).

    A circle is a conservative stand-in for the footprint; W2's footprint
    polygon can replace it after merge."""
    gt = np.asarray(gt, float)
    d = np.hypot(gt[:, 1] - obj_xy[0], gt[:, 2] - obj_xy[1])
    return float(d.min() - obj_radius_m - footprint_radius_m)
