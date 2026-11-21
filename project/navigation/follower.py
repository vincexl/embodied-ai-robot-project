"""Line-following control law on the absolute map pose (NV-2, NV-3).

Claude-written (2026-11-20). No ROS.

The pen tip is BEHIND the axle. Steering a point behind the axle directly while
driving forward is unstable (its zero dynamics diverge: holding the pen on the line
makes the heading error grow), so the law steers a look-ahead point Q, Ld ahead of
base_link, onto the base_link line that puts the pen on the drawn line (the drawn
line shifted by the pen's offset). With e_Q = e_base + Ld sin(psi):

    omega = (-k e_Q - v sin(psi)) / (Ld cos(psi)),   k = v / decay_m

so e_Q decays over decay_m of travel, and psi decays over Ld of travel. Both the
lateral and the heading error are in the law (look-ahead law, as in the Lianshi
patent cited in the report). When base_link is on its line with zero heading
error, the pen tip is exactly on the drawn line. The errors that are REPORTED and
used for the 15 mm abort are the pen tip's own (lateral distance of the pen tip
from the drawn line).

Speed: ramps up at accel, and near the end v = k_stop * remaining (never below
v_min), so the robot arrives slowly and stops on the remaining distance measured
on the absolute pose (NV-3). There is no coast-time constant.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import Point, Pose, body_point, wrap


@dataclass
class FollowerParams:
    lookahead_m: float = 0.08
    decay_m: float = 0.045
    w_max: float = 0.8           # rad/s
    accel: float = 0.15          # m/s^2
    v_min: float = 0.008         # m/s, creep speed for the last millimetres
    k_stop: float = 1.2          # 1/s: v = k_stop * remaining near the end
    stop_tol_m: float = 0.0015
    # turning in place
    k_turn: float = 2.0
    w_turn_max: float = 0.6
    w_turn_min: float = 0.08
    turn_tol_deg: float = 0.5


@dataclass
class AxisErrors:
    s: float          # along the axis from A, of the tracked point (m)
    remaining: float  # s_end - s
    lateral: float    # signed, + = left of the axis (m)
    heading: float    # robot heading minus axis heading (rad)


def axis_errors(pose: Pose, a: Point, b: Point, offset: tuple[float, float], s_end: float) -> AxisErrors:
    """Errors of the robot point at `offset` (body frame) relative to the infinite line a->b."""
    h = math.atan2(b[1] - a[1], b[0] - a[0])
    c, s = math.cos(h), math.sin(h)
    px, py = body_point(pose, offset[0], offset[1])
    dx, dy = px - a[0], py - a[1]
    along = dx * c + dy * s
    lat = -dx * s + dy * c
    return AxisErrors(along, s_end - along, lat, wrap(pose[2] - h))


def follow_cmd(pose: Pose, a: Point, b: Point, pen: tuple[float, float], v: float,
               p: FollowerParams) -> float:
    """Turn rate that brings base_link onto the line that puts point `pen` on a->b."""
    # base_link's own target line: the pen line moved by the pen's lateral offset
    e = axis_errors(pose, a, b, (0.0, pen[1]), 0.0)
    psi = e.heading
    eq = e.lateral + p.lookahead_m * math.sin(psi)
    k = max(abs(v), 0.01) / p.decay_m
    cos_psi = max(math.cos(psi), 0.2)
    w = (-k * eq - v * math.sin(psi)) / (p.lookahead_m * cos_psi)
    return max(-p.w_max, min(p.w_max, w))


def speed_cmd(v_prev: float, v_max: float, remaining: float, dt: float, p: FollowerParams) -> float:
    v_ramp = v_prev + p.accel * dt
    v_end = max(p.v_min, p.k_stop * remaining)
    return max(0.0, min(v_max, v_ramp, v_end))


def turn_cmd(heading: float, target: float, p: FollowerParams) -> tuple[float, float]:
    """(turn rate, error) for turning in place toward target."""
    err = wrap(target - heading)
    w = p.k_turn * err
    mag = min(p.w_turn_max, max(p.w_turn_min, abs(w)))
    return math.copysign(mag, err), err
