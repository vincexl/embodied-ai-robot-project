"""Global localizer: scan-to-drawing ICP fused with the wheel + IMU EKF (LC-1 to LC-5).

Claude-written (2026-11-20). No ROS; nodes/localizer_node.py wraps it.

Layers
  odom layer   robot_localization EKF (config/ekf_odom.yaml): wheels + IMU,
               smooth, publishes odom -> base_link and /odometry/filtered. Unchanged.
  global layer this file: a 3-state Kalman filter on the robot's pose in the map
               (= drawing) frame. Prediction = the odom layer's motion since the last
               step; measurement = the ICP pose of each scan. It publishes
               map -> odom = (map pose) (+) (odom pose)^-1, and /odometry/global.

Why our own small filter and not robot_localization with the ICP pose as pose0:
  * the gate must be metric (15 cm / 10 deg, LC-3). robot_localization only has a
    Mahalanobis threshold, which depends on the covariances it is given; the
    slam_toolbox fix it accepted 72 cm off (run 49) passed exactly that kind of gate;
  * the wheels and the IMU are already fused once in the odom EKF; a second EKF that
    fuses them again double-counts them;
  * the measurement must be applied at the scan's own time (the odom buffer below),
    and every rejection must be logged with its reason. Both are a few lines here.
The filter is 3x3 with one matrix inverse per scan.
"""
from __future__ import annotations

import bisect
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .geometry import Pose, compose, inverse, relative, wrap
from .icp import IcpParams, MatchResult, match, match_multistart


@dataclass
class LocalizerParams:
    gate_xy_m: float = 0.15          # LC-3
    gate_yaw_deg: float = 10.0       # LC-3
    silent_timeout_s: float = 1.5    # LC-4, same limit as the executor's loc_silent_s
    max_consecutive_rejects: int = 20
    # process noise of the odom layer's motion, 1 sigma
    q_xy_per_m: float = 0.02         # 2 % of distance driven
    q_yaw_per_m_deg: float = 0.5
    q_yaw_per_rad: float = 0.02      # 2 % of the angle turned (IMU heading is good)
    # initialization (LC-2)
    init_scans: int = 10
    init_agree_xy_m: float = 0.01    # std of the per-scan fixes (robot standing still)
    init_agree_yaw_deg: float = 0.5
    # two dock matches farther apart than 3 cm or this many degrees, fitting equally well,
    # are "ambiguous" (the real C1 on the paper test lands 2-3 deg apart; Claude, 2026-11-26)
    ambiguity_yaw_deg: float = 2.0
    init_max_sigma_xy_m: float = 0.01
    init_max_offset_m: float = 0.15  # refined pose farther than this from the dock: refuse
    init_max_offset_deg: float = 10.0
    # D5 comparison (W8, 2026-11-21): False = the dock match (LC-2) is the only lidar fix;
    # afterwards map -> odom stays frozen and the pose is the dock match composed with the
    # wheel + IMU EKF. health() says so ("corrections": "off").
    corrections: bool = True
    icp: IcpParams = field(default_factory=IcpParams)


class OdomBuffer:
    """Recent (time, odom pose, twist) samples; interpolates the odom pose at a scan time."""

    def __init__(self, horizon_s: float = 2.0) -> None:
        self.t: deque[float] = deque()
        self.p: deque[Pose] = deque()
        self.v: deque[tuple[float, float]] = deque()
        self.horizon = horizon_s

    def add(self, t: float, pose: Pose, twist: tuple[float, float] = (0.0, 0.0)) -> None:
        if self.t and t < self.t[-1]:
            return
        self.t.append(t)
        self.p.append(pose)
        self.v.append(twist)
        while len(self.t) > 2 and self.t[-1] - self.t[0] > self.horizon:
            self.t.popleft()
            self.p.popleft()
            self.v.popleft()

    def latest(self) -> tuple[float, Pose, tuple[float, float]] | None:
        return (self.t[-1], self.p[-1], self.v[-1]) if self.t else None

    def at(self, t: float, max_extrapolate_s: float = 0.2) -> Pose | None:
        """Odom pose at time t (linear interpolation), or None if t is not covered."""
        if not self.t:
            return None
        ts = list(self.t)
        if t <= ts[0]:
            return self.p[0] if ts[0] - t <= max_extrapolate_s else None
        if t >= ts[-1]:
            return self.p[-1] if t - ts[-1] <= max_extrapolate_s else None
        i = bisect.bisect_left(ts, t)
        t0, t1 = ts[i - 1], ts[i]
        a, b = self.p[i - 1], self.p[i]
        f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), wrap(a[2] + f * wrap(b[2] - a[2])))


@dataclass
class InitResult:
    ok: bool
    reason: str
    pose: Pose | None = None
    sigma_xy_m: float = float("inf")
    details: list[dict] = field(default_factory=list)


UPDATE_COLUMNS = ["t", "accepted", "x", "y", "yaw", "dx", "dy", "dyaw", "residual_m",
                  "gate_dist_m", "gate_dyaw_deg", "reason"]


def update_row(d: dict) -> dict:
    """One decision -> one row of <run_dir>/estimate/updates.csv (W6's RUN_FOLDERS.md:
    t, accepted (1/0), dx, dy, dyaw = jump from the prediction; plus the measured pose,
    the ICP residual, the gate distance and the reason). Angles in radians, except
    gate_dyaw_deg."""
    return {"t": d["t"], "accepted": 1 if d.get("accepted") else 0,
            "x": d.get("x"), "y": d.get("y"), "yaw": round(math.radians(d.get("yaw_deg", 0.0)), 5),
            "dx": d.get("dx"), "dy": d.get("dy"), "dyaw": round(math.radians(d.get("dyaw_deg", 0.0)), 5),
            "residual_m": d.get("residual_m"), "gate_dist_m": d.get("innovation_m"),
            "gate_dyaw_deg": d.get("innovation_deg"), "reason": d.get("reason", "")}


class GlobalLocalizer:
    def __init__(self, segs: np.ndarray, params: LocalizerParams | None = None) -> None:
        self.segs = segs
        self.p = params or LocalizerParams()
        self.x: Pose | None = None           # map pose of base_link at odom_ref
        self.odom_ref: Pose | None = None
        self.P = np.diag([1.0, 1.0, 1.0])
        self.state = "uninitialized"
        self.refusal = ""
        self.last_accept_t: float | None = None
        self.n_accepted = 0
        self.n_rejected = 0
        self.consecutive_rejects = 0
        self.last_match: MatchResult | None = None
        self.rejections: deque[dict] = deque(maxlen=200)
        self.last_odom_t: float | None = None      # corrections off: the pose's last update
        self.dr_P: np.ndarray | None = None         # corrections off: dead-reckoning covariance

    # ----- LC-2: start pose -------------------------------------------------
    def initialize(self, scans: list[np.ndarray], dock: Pose, odom_pose: Pose, t: float) -> InitResult:
        """Refine the dock pose from scans taken while the robot stands still."""
        p = self.p
        if len(scans) < p.init_scans:
            return self._refuse(f"only {len(scans)} scans before motion (need {p.init_scans})")
        bests: list[MatchResult] = []
        details = []
        for pts in scans[-p.init_scans:]:
            best, allres = match_multistart(pts, self.segs, dock, params=p.icp)
            details.append(best.summary())
            amb = self._ambiguity(best, allres)
            if amb:
                return self._refuse(amb, details)
            bests.append(best)
        good = [b for b in bests if b.ok]
        if len(good) < p.init_scans - 1:
            bad = next(b for b in bests if not b.ok)
            return self._refuse(f"no confident match to the drawing: {bad.reason}", details)
        xs = np.array([b.pose[0] for b in good])
        ys = np.array([b.pose[1] for b in good])
        yaws = np.array([b.pose[2] for b in good])
        yaw = math.atan2(np.sin(yaws).mean(), np.cos(yaws).mean())
        spread_xy = float(np.sqrt(np.mean((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2)))
        spread_yaw = float(np.sqrt(np.mean([wrap(a - yaw) ** 2 for a in yaws])))
        if spread_xy > p.init_agree_xy_m or spread_yaw > math.radians(p.init_agree_yaw_deg):
            return self._refuse(f"scans disagree (std {spread_xy * 100:.1f} cm / "
                                f"{math.degrees(spread_yaw):.2f} deg; is the robot moving, or "
                                "is something unmapped close to it?)", details)
        pose = (float(xs.mean()), float(ys.mean()), yaw)
        off = math.hypot(pose[0] - dock[0], pose[1] - dock[1])
        off_yaw = abs(wrap(pose[2] - dock[2]))
        if off > p.init_max_offset_m or off_yaw > math.radians(p.init_max_offset_deg):
            return self._refuse(f"the scans put the robot {off * 100:.1f} cm / "
                                f"{math.degrees(off_yaw):.1f} deg from the dock pose; place it on "
                                "the dock mark", details)
        cov = sum(b.cov for b in good) / len(good)   # not /N: the scans share the map error
        sig = float(math.sqrt(np.linalg.eigvalsh(cov[:2, :2]).max()))
        if sig > p.init_max_sigma_xy_m:
            return self._refuse(f"position sigma {sig * 100:.1f} cm at the dock is above "
                                f"{p.init_max_sigma_xy_m * 100:.0f} cm", details)
        self.x, self.odom_ref, self.P = pose, odom_pose, cov
        self.state, self.refusal = "ok", ""
        self.last_accept_t = t
        self.consecutive_rejects = 0
        return InitResult(True, "ok", pose, sig, details)

    def _ambiguity(self, best: MatchResult, allres: list[MatchResult]) -> str:
        for r in allres:
            if not r.ok or r is best:
                continue
            far = math.hypot(r.pose[0] - best.pose[0], r.pose[1] - best.pose[1]) > 0.03 \
                or abs(wrap(r.pose[2] - best.pose[2])) > math.radians(self.p.ambiguity_yaw_deg)
            if far and r.n_inliers >= 0.9 * best.n_inliers and r.rms <= 1.2 * best.rms + 0.001:
                return ("ambiguous match: two poses " f"{math.hypot(r.pose[0] - best.pose[0], r.pose[1] - best.pose[1]) * 100:.0f} cm "
                        "apart fit the scan equally well")
        return ""

    def _refuse(self, reason: str, details: list | None = None) -> InitResult:
        self.state, self.refusal = "refused", reason
        return InitResult(False, reason, details=details or [])

    def set_pose(self, pose: Pose, odom_pose: Pose, t: float, sigma_xy: float = 0.01,
                 sigma_yaw_deg: float = 1.0) -> None:
        """Force a pose (tests, or an operator override); counts as an accepted update."""
        self.x, self.odom_ref = pose, odom_pose
        self.P = np.diag([sigma_xy ** 2, sigma_xy ** 2, math.radians(sigma_yaw_deg) ** 2])
        self.state, self.last_accept_t = "ok", t

    # ----- prediction and update -------------------------------------------
    def predict(self, odom_pose: Pose) -> tuple[Pose, np.ndarray]:
        """Map pose at odom_pose, and its covariance (does not change the state)."""
        assert self.x is not None and self.odom_ref is not None
        d = relative(self.odom_ref, odom_pose)
        xp = compose(self.x, d)
        ds = math.hypot(d[0], d[1])
        dx_map, dy_map = xp[0] - self.x[0], xp[1] - self.x[1]
        F = np.array([[1.0, 0.0, -dy_map], [0.0, 1.0, dx_map], [0.0, 0.0, 1.0]])
        q_xy = (self.p.q_xy_per_m * ds) ** 2 + 1e-8
        q_yaw = (self.p.q_yaw_per_rad * abs(d[2])) ** 2 + (math.radians(self.p.q_yaw_per_m_deg) * ds) ** 2 + 1e-9
        P = F @ self.P @ F.T + np.diag([q_xy, q_xy, q_yaw])
        return xp, P

    def update(self, points: np.ndarray, odom_at_scan: Pose, t: float) -> dict:
        """Match one scan (ICP from the prediction) and fuse it if it passes the gate."""
        if self.x is None:
            return {"accepted": False, "reason": "not initialized"}
        xp, _ = self.predict(odom_at_scan)
        m = match(points, self.segs, xp, self.p.icp)
        self.last_match = m
        return self.fuse(m.pose, m.cov, m.ok, m.reason, odom_at_scan, t, m.summary())

    def inject_false_update(self, dx: float, dy: float, dyaw: float, odom_at: Pose, t: float) -> dict:
        """Scenario S5 hook (sim only): one confident fix offset from the prediction."""
        xp, _ = self.predict(odom_at)
        meas = (xp[0] + dx, xp[1] + dy, wrap(xp[2] + dyaw))
        return self.fuse(meas, np.diag([1e-6, 1e-6, 1e-6]), True, "", odom_at, t,
                         {"source": "injected", "rms_m": 0.0})

    def fuse(self, meas: Pose, cov: np.ndarray, ok: bool, why: str, odom_at: Pose, t: float,
             summary: dict | None = None) -> dict:
        """Gate and fuse one map-pose measurement (ICP, or AMCL in the fallback mode)."""
        if self.x is None:
            return {"accepted": False, "reason": "not initialized"}
        if not self.p.corrections:          # D5: nothing is fused after the dock match
            return {"accepted": False, "reason": "corrections off", "t": round(t, 3)}
        xp, P = self.predict(odom_at)
        self.x, self.odom_ref, self.P = xp, odom_at, P
        nu = np.array([meas[0] - xp[0], meas[1] - xp[1], wrap(meas[2] - xp[2])])
        dxy = float(math.hypot(nu[0], nu[1]))
        dyaw = float(abs(nu[2]))
        decision = {"t": round(t, 3), "x": round(meas[0], 4), "y": round(meas[1], 4),
                    "yaw_deg": round(math.degrees(meas[2]), 3),
                    "dx": round(float(nu[0]), 4), "dy": round(float(nu[1]), 4),
                    "dyaw_deg": round(math.degrees(float(nu[2])), 3),
                    "residual_m": (summary or {}).get("rms_m"), "match": summary or {},
                    "innovation_m": round(dxy, 4), "innovation_deg": round(math.degrees(dyaw), 2)}
        reason = ""
        if not ok:
            reason = f"no fix: {why}"
        elif dxy > self.p.gate_xy_m or dyaw > math.radians(self.p.gate_yaw_deg):
            reason = (f"gated: {dxy * 100:.1f} cm / {math.degrees(dyaw):.1f} deg from the prediction "
                      f"(limit {self.p.gate_xy_m * 100:.0f} cm / {self.p.gate_yaw_deg:.0f} deg)")
        if reason:
            self.n_rejected += 1
            self.consecutive_rejects += 1
            decision.update(accepted=False, reason=reason)
            self.rejections.append(decision)
            if self.consecutive_rejects >= self.p.max_consecutive_rejects:
                self.state = "lost"
            return decision
        K = P @ np.linalg.inv(P + cov)
        corr = K @ nu
        self.x = (xp[0] + corr[0], xp[1] + corr[1], wrap(xp[2] + corr[2]))
        self.P = (np.eye(3) - K) @ P
        self.P = 0.5 * (self.P + self.P.T)
        self.n_accepted += 1
        self.consecutive_rejects = 0
        self.last_accept_t = t
        self.state = "ok"
        decision.update(accepted=True, reason="ok")
        return decision

    # ----- outputs ----------------------------------------------------------
    def map_to_odom(self) -> Pose | None:
        if self.x is None or self.odom_ref is None:
            return None
        return compose(self.x, inverse(self.odom_ref))

    def global_pose(self, odom_pose: Pose, t: float | None = None) -> tuple[Pose, np.ndarray] | None:
        """Map pose at odom_pose. With corrections off the covariance stays the dock match's
        (map -> odom is frozen, so that is the frame's uncertainty); the dead-reckoning growth
        is kept apart and reported in health() as sigma_xy_dead_reckoning_m."""
        if self.x is None:
            return None
        xp, P = self.predict(odom_pose)
        if self.p.corrections:
            return xp, P
        if t is not None:
            self.last_odom_t = t
        self.dr_P = P
        return xp, self.P

    def health(self, now: float) -> dict:
        age = None if self.last_accept_t is None else now - self.last_accept_t
        fix_age = age
        if not self.p.corrections and self.state == "ok" and self.last_odom_t is not None:
            age = now - self.last_odom_t      # the pose is updated by the odom layer only
        state = self.state
        if state == "ok" and age is not None and age > self.p.silent_timeout_s:
            state = "stale"
        sig_xy = float(math.sqrt(max(np.linalg.eigvalsh(self.P[:2, :2]).max(), 0.0)))
        out = {"stamp": round(now, 3), "state": state,
               "last_update_age_s": None if age is None else round(age, 3),
               "accepted": self.n_accepted, "rejected": self.n_rejected,
               "consecutive_rejects": self.consecutive_rejects,
               "sigma_xy_m": round(sig_xy, 4),
               "sigma_yaw_deg": round(math.degrees(math.sqrt(max(self.P[2, 2], 0.0))), 3),
               "quality": round(self.last_match.quality, 3) if self.last_match else 0.0}
        out["corrections"] = "on" if self.p.corrections else "off"
        if not self.p.corrections:
            out["last_lidar_fix_age_s"] = None if fix_age is None else round(fix_age, 3)
            dr = self.dr_P if self.dr_P is not None else self.P
            out["sigma_xy_dead_reckoning_m"] = round(
                float(math.sqrt(max(np.linalg.eigvalsh(dr[:2, :2]).max(), 0.0))), 4)
            out["note"] = ("lidar corrections off (D5): pose = dock match + wheel/IMU odometry; "
                           "sigma_xy_m is the dock match's, last_update_age_s is the odometry's")
        if self.refusal:
            out["refusal"] = self.refusal
        if self.rejections:
            last = self.rejections[-1]
            out["last_rejection"] = {"t": last["t"], "reason": last["reason"]}
        if self.x is not None:
            out["pose"] = {"x": round(self.x[0], 4), "y": round(self.x[1], 4),
                           "yaw_deg": round(math.degrees(self.x[2]), 2)}
        return out
