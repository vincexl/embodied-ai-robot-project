"""Lightweight 2D kinematic simulator for testing without Gazebo.

Claude-written (2026-11-20). Test support, not used on the robot.

  * differential drive with command latency and acceleration limits;
  * wheel odometry with wheel-scale errors and noise, and an IMU-like heading
    with a slow bias drift: together they play the role of the odom EKF
    (/odometry/filtered), starting at (0, 0, 0) like robot_localization does;
  * synthetic 720-bin scans (10 Hz, -pi..pi) ray-cast from the TRUE laser pose
    against the mission's obstacles, plus unmapped clutter (room walls) and
    inserted objects, with Gaussian range noise and the C1's 0.12 m minimum range;
  * a pen stage with the firmware's timing: 0.6 s move, 2 s watchdog, and a trace
    of the true pen tip while it is down.

SimIO adapts it to executor.RobotIO and runs the GlobalLocalizer on every scan,
recording estimate-vs-truth errors (LC-6).
"""
from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from .geometry import Point, Pose, body_point, compose, polygon_edges, segments_array, wrap
from .icp import scan_to_points
from .localizer import GlobalLocalizer, OdomBuffer
from .mission import Mission
from .robot import RobotGeometry

N_BINS = 720
ANGLE_MIN = -math.pi
ANGLE_INC = 2 * math.pi / N_BINS


@dataclass
class SimParams:
    dt: float = 0.005
    latency_s: float = 0.06           # Wi-Fi + firmware delay of a velocity command
    accel: float = 0.5                # m/s^2
    alpha: float = 4.0                # rad/s^2
    left_scale: float = 1.004         # odometry's belief / truth, per wheel
    right_scale: float = 0.997
    wheel_noise: float = 0.002        # relative noise on each wheel step
    imu_drift_deg_per_s: float = 0.003  # random-walk sigma of the heading bias per sqrt(s)
    range_sigma: float = 0.008        # m, 1 sigma
    range_min: float = 0.12
    range_max: float = 12.0
    scan_hz: float = 10.0
    odom_hz: float = 50.0
    room: tuple[float, float, float, float] | None = (-0.8, -0.8, 2.9, 2.4)  # unmapped walls
    map_error_m: float = 0.0          # each real box is shifted by up to this from the drawing
    map_error_deg: float = 0.0        # and turned by up to this (taping error)
    time_increment: float = 0.0       # > 0: rays are swept over the scan (motion skew)
    seed: int = 1


def raycast(origin: Point, angles: np.ndarray, segs: np.ndarray, max_range: float) -> np.ndarray:
    d = np.column_stack([np.cos(angles), np.sin(angles)])            # (N, 2)
    a, e = segs[:, 0:2], segs[:, 2:4] - segs[:, 0:2]                 # (M, 2)
    ao = a - np.asarray(origin)                                      # (M, 2)
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]   # cross(d, e)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (ao[None, :, 0] * e[None, :, 1] - ao[None, :, 1] * e[None, :, 0]) / den
        u = (ao[None, :, 0] * d[:, None, 1] - ao[None, :, 1] * d[:, None, 0]) / den
    ok = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0.0) & (u <= 1.0)
    t = np.where(ok, t, np.inf)
    r = t.min(axis=1)
    r[r > max_range] = np.inf
    return r


class Sim2D:
    def __init__(self, mission: Mission, robot: RobotGeometry | None = None,
                 params: SimParams | None = None, start: Pose | None = None,
                 objects: list[list[Point]] | None = None) -> None:
        self.m = mission
        self.robot = robot or RobotGeometry()
        self.p = params or SimParams()
        self.rng = random.Random(self.p.seed)
        self.np_rng = np.random.default_rng(self.p.seed)
        self.t = 0.0
        self.true: Pose = start or mission.dock
        self.v = self.w = 0.0
        self.cmd_queue: deque[tuple[float, float, float]] = deque()
        self.cmd_now = (0.0, 0.0)
        self.odom: Pose = (0.0, 0.0, 0.0)
        self._yaw0 = self.true[2]
        self.imu_bias = 0.0
        self.objects: list[list[Point]] = [list(o) for o in (objects or [])]
        self.pen_state = 0            # 0 up, 1 down, 2 moving
        self._pen_target = 0
        self._pen_until = 0.0
        self._last_down_cmd = -1e9
        self.trace: list[list[Point]] = []
        self.pen_cmds: list[tuple[float, int]] = []
        self._static = self._real_boxes()
        if self.p.room:
            x0, y0, x1, y1 = self.p.room
            self._static += polygon_edges([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])

    def _real_boxes(self) -> list[tuple[Point, Point]]:
        """The boxes as they really stand: the drawing plus a small taping error."""
        segs: list[tuple[Point, Point]] = []
        for ob in self.m.obstacles + self.m.landmarks:
            if not ob.mapped:
                continue
            poly = ob.polygon
            if self.p.map_error_m > 0 or self.p.map_error_deg > 0:
                cx = sum(x for x, _ in poly) / len(poly)
                cy = sum(y for _, y in poly) / len(poly)
                dx = self.rng.uniform(-self.p.map_error_m, self.p.map_error_m)
                dy = self.rng.uniform(-self.p.map_error_m, self.p.map_error_m)
                da = math.radians(self.rng.uniform(-self.p.map_error_deg, self.p.map_error_deg))
                c, s = math.cos(da), math.sin(da)
                poly = [(cx + dx + c * (x - cx) - s * (y - cy), cy + dy + s * (x - cx) + c * (y - cy))
                        for x, y in poly]
            segs += polygon_edges(poly)
        return segs

    # ----- inputs -----
    def cmd(self, v: float, w: float) -> None:
        self.cmd_queue.append((self.t + self.p.latency_s, v, w))

    def pen(self, cmd: int) -> None:
        self.pen_cmds.append((self.t, cmd))
        if cmd >= 100:
            return                         # a pen setting (press 100+n, depth 200+n): no motion
        if cmd == 1:
            self._last_down_cmd = self.t
        target = 1 if cmd == 1 else 0      # 0 up, 2 home: both end with the pen up
        if target != self._pen_target:
            self._pen_target = target
            self.pen_state = 2
            self._pen_until = self.t + 0.6

    # ----- outputs -----
    def pen_tip(self) -> Point:
        return body_point(self.true, *self.robot.pen)

    def laser_pose(self) -> Pose:
        lx, ly, lyaw = self.robot.laser
        return compose(self.true, (lx, ly, lyaw))

    def scan(self) -> np.ndarray:
        segs = list(self._static)
        for poly in self.objects:
            segs += polygon_edges(poly)
        lp = self.laser_pose()
        arr = segments_array(segs)
        if self.p.time_increment > 0 and (abs(self.v) > 1e-6 or abs(self.w) > 1e-6):
            # each ray leaves from where the laser is at that ray's time (stamp = first ray)
            r = np.empty(N_BINS)
            for k0 in range(0, N_BINS, 36):
                tk = (k0 + 18) * self.p.time_increment
                pose_k = compose(self.true, (self.v * tk, 0.0, self.w * tk))
                lk = compose(pose_k, self.robot.laser)
                idx = np.arange(k0, min(k0 + 36, N_BINS))
                r[idx] = raycast(lk[:2], lk[2] + ANGLE_MIN + idx * ANGLE_INC, arr, self.p.range_max)
        else:
            angles = lp[2] + ANGLE_MIN + np.arange(N_BINS) * ANGLE_INC
            r = raycast(lp[:2], angles, arr, self.p.range_max)
        r = r + self.np_rng.normal(0.0, self.p.range_sigma, r.size)
        r[r < self.p.range_min] = np.inf      # the C1 filter drops close returns
        return r

    # ----- physics -----
    def step(self) -> None:
        dt = self.p.dt
        while self.cmd_queue and self.cmd_queue[0][0] <= self.t:
            _, v, w = self.cmd_queue.popleft()
            self.cmd_now = (v, w)
        tv, tw = self.cmd_now
        self.v += max(-self.p.accel * dt, min(self.p.accel * dt, tv - self.v))
        self.w += max(-self.p.alpha * dt, min(self.p.alpha * dt, tw - self.w))
        # true motion (midpoint)
        x, y, th = self.true
        thm = th + self.w * dt / 2
        self.true = (x + self.v * dt * math.cos(thm), y + self.v * dt * math.sin(thm), wrap(th + self.w * dt))
        # odometry: per-wheel distance with scale error and noise
        L = self.robot.track
        sl, sr = (self.v - self.w * L / 2) * dt, (self.v + self.w * L / 2) * dt
        sl *= self.p.left_scale * (1 + self.rng.gauss(0, self.p.wheel_noise))
        sr *= self.p.right_scale * (1 + self.rng.gauss(0, self.p.wheel_noise))
        ds = (sl + sr) / 2
        self.imu_bias += self.rng.gauss(0, math.radians(self.p.imu_drift_deg_per_s) * math.sqrt(dt))
        yaw_odom = wrap(self.true[2] - self._yaw0 + self.imu_bias)
        ox, oy, oth = self.odom
        mid = oth + wrap(yaw_odom - oth) / 2
        self.odom = (ox + ds * math.cos(mid), oy + ds * math.sin(mid), yaw_odom)
        # pen stage
        if self.pen_state == 2 and self.t >= self._pen_until:
            self.pen_state = self._pen_target
            if self.pen_state == 1:
                self.trace.append([])
        if self.pen_state == 1 and self.t - self._last_down_cmd > 2.0:   # firmware watchdog
            self._pen_target, self.pen_state, self._pen_until = 0, 2, self.t + 0.6
        if self.pen_state == 1 and self.trace:
            tip = self.pen_tip()
            if not self.trace[-1] or math.dist(self.trace[-1][-1], tip) > 0.0005:
                self.trace[-1].append(tip)
        self.t += dt


@dataclass
class Faults:
    """Scan faults for scenario S5: drop windows and false fixes."""
    drop: list[tuple[float, float]] = field(default_factory=list)          # (t0, t1)
    shift: list[tuple[float, float, Pose]] = field(default_factory=list)   # (t0, t1, body offset)

    def apply(self, t: float, pts: np.ndarray) -> np.ndarray | None:
        if any(a <= t < b for a, b in self.drop):
            return None
        for a, b, off in self.shift:
            if a <= t < b:
                # points seen as if the robot stood at pose (+) off: ICP then finds a
                # fix about |off| away from the truth
                c, s = math.cos(-off[2]), math.sin(-off[2])
                q = pts - np.array(off[:2])
                return q @ np.array([[c, s], [-s, c]])
        return pts


class SimIO:
    """executor.RobotIO on top of Sim2D + GlobalLocalizer."""

    def __init__(self, sim: Sim2D, loc: GlobalLocalizer, faults: Faults | None = None,
                 stop_fn: Callable[[float], str | None] | None = None) -> None:
        self.sim, self.loc = sim, loc
        self.faults = faults or Faults()
        self.stop_fn = stop_fn
        self.deskew = True
        self.missing_fn: Callable[[float], bool] | None = None
        self.paths: list[tuple[float, list[Point]]] = []
        self.buf = OdomBuffer()
        self._next_odom = 0.0
        self._next_scan = 0.0
        self.errors: list[dict] = []        # estimate vs truth at each scan
        self.decisions: list[dict] = []
        self.cmds: list[tuple[float, float, float, int]] = []   # (t, v, w, pen state)
        self.buf.add(0.0, sim.odom)

    # RobotIO
    def now(self) -> float:
        return self.sim.t

    def sleep(self, dt: float) -> None:
        end = self.sim.t + dt
        while self.sim.t < end - 1e-9:
            self.sim.step()
            if self.sim.t >= self._next_odom:
                self.buf.add(self.sim.t, self.sim.odom, (self.sim.v, self.sim.w))
                self._next_odom += 1.0 / self.sim.p.odom_hz
            if self.sim.t >= self._next_scan:
                self._next_scan += 1.0 / self.sim.p.scan_hz
                self._on_scan()

    def scan_points(self) -> np.ndarray:
        r = self.sim.scan()
        return scan_to_points(r, ANGLE_MIN, ANGLE_INC, self.sim.robot.laser,
                              self.sim.p.range_min, self.sim.p.range_max,
                              time_increment=self.sim.p.time_increment if self.deskew else 0.0,
                              twist=(self.sim.v, self.sim.w))

    def _on_scan(self) -> None:
        if self.loc.x is None:
            return
        pts = self.faults.apply(self.sim.t, self.scan_points())
        if pts is None:
            return
        odom = self.buf.at(self.sim.t)
        if odom is None:
            return
        d = self.loc.update(pts, odom, self.sim.t)
        self.decisions.append(d)
        est = self.loc.x
        tr = self.sim.true
        pen_est = body_point(est, *self.sim.robot.pen)
        pen_true = self.sim.pen_tip()
        self.errors.append({"t": self.sim.t, "moving": abs(self.sim.v) > 1e-3 or abs(self.sim.w) > 1e-3,
                            "pen_down": self.sim.pen_state == 1, "accepted": d.get("accepted", False),
                            "err_m": math.dist(est[:2], tr[:2]), "err_yaw": abs(wrap(est[2] - tr[2])),
                            "pen_err_m": math.dist(pen_est, pen_true)})

    def pose(self) -> Pose | None:
        latest = self.buf.latest()
        if latest is None or self.loc.x is None:
            return None
        return self.loc.global_pose(latest[1])[0]

    def loc_age(self) -> float:
        return float("inf") if self.loc.last_accept_t is None else self.sim.t - self.loc.last_accept_t

    def loc_sigma_xy(self) -> float:
        return self.loc.health(self.sim.t)["sigma_xy_m"]

    def loc_state(self) -> str:
        return self.loc.health(self.sim.t)["state"]

    def cmd(self, v: float, w: float) -> None:
        self.cmds.append((self.sim.t, v, w, self.sim.pen_state))
        self.sim.cmd(v, w)

    def pen(self, cmd: int) -> None:
        self.sim.pen(cmd)

    def pen_state(self) -> int | None:
        return self.sim.pen_state

    def stop_requested(self) -> str | None:
        return self.stop_fn(self.sim.t) if self.stop_fn else None

    def drive_problem(self) -> str | None:
        return None

    def line_missing(self) -> bool:
        return bool(self.missing_fn(self.sim.t)) if self.missing_fn else False

    def publish_path(self, points: list[Point], heading: float | None = None) -> None:
        self.paths.append((self.sim.t, list(points)))

    # helpers for tests
    def initialize(self, n: int | None = None):
        scans = []
        for _ in range(n or self.loc.p.init_scans):
            self.sleep(1.0 / self.sim.p.scan_hz)
            scans.append(self.scan_points())
        res = self.loc.initialize(scans, self.sim.m.dock, self.buf.latest()[1], self.sim.t)
        return res


def trace_metrics(trace: list[Point], a: Point, b: Point) -> dict:
    """Score a drawn pen trace against the drawing's line a->b (ground truth, metres -> mm).

    straightness: largest distance of the trace from its own best-fit line (AC-1);
    start/end error: distance of the trace's first/last point from a/b (AC-2);
    heading: angle between the best-fit line and a->b (AC-3);
    max_offset: largest distance of the trace from the drawing's line."""
    pts = np.asarray(trace, dtype=float)
    if len(pts) < 3:
        return {"n": int(len(pts))}
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c)
    d = vt[0]
    n = np.array([-d[1], d[0]])
    straight = float(np.abs((pts - c) @ n).max())
    u = np.array(b, dtype=float) - np.array(a, dtype=float)
    u /= np.linalg.norm(u)
    if d @ u < 0:
        d = -d
    heading = math.degrees(math.atan2(d[0] * u[1] - d[1] * u[0], d @ u))
    nu = np.array([-u[1], u[0]])
    offset = float(np.abs((pts - np.array(a)) @ nu).max())
    return {"n": int(len(pts)), "straightness_mm": round(straight * 1000, 2),
            "start_error_mm": round(math.dist(pts[0], a) * 1000, 2),
            "end_error_mm": round(math.dist(pts[-1], b) * 1000, 2),
            "heading_deg": round(abs(heading), 3), "max_offset_mm": round(offset * 1000, 2),
            "length_m": round(float(np.linalg.norm(pts[-1] - pts[0])), 4)}
