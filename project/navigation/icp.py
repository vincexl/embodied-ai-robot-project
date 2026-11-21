"""Point-to-line ICP of one lidar scan against the drawing's segments (decision D6).

Claude-written (2026-11-20). No ROS. The map is the list of obstacle and landmark
edges from mission.json, in the map (= drawing) frame. Each scan point is paired
with its nearest map segment; the pose update minimises the distance of each point
to the LINE through its segment (point-to-line), which converges in a few
iterations on straight box faces.

Outlier rejection, so unexpected objects and unmapped walls do not pull the fit:
  * a point farther than a distance threshold from every map segment is dropped;
    the threshold shrinks over the iterations (15 cm -> 3 cm) so a bad start can
    still be pulled in, but the final fit only uses points on the mapped faces;
  * the remaining points get Huber weights (full weight inside 1 cm).
The result carries a covariance from the normal equations, so a scan that sees
only parallel faces reports a large uncertainty along them instead of a false fix.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .geometry import Pose, wrap

DEFAULT_SCHEDULE = (0.15, 0.10, 0.06, 0.04, 0.03)


@dataclass
class IcpParams:
    schedule: tuple[float, ...] = DEFAULT_SCHEDULE   # inlier distance per iteration, m
    max_iter: int = 25
    huber_m: float = 0.01
    min_inliers: int = 30          # fewer points on mapped faces: no fix
    max_rms_m: float = 0.025       # worse fit: no fix (C1 noise is about 1-3 cm)
    min_sigma_m: float = 0.004     # floor for the per-point noise used in the covariance
    cov_inflation: float = 4.0     # scan points are not independent (systematic range error)
    max_sigma_xy_m: float = 0.05   # a fix with a worse position sigma is "degenerate"
    adaptive_k: float = 3.0        # final inlier distance >= k * robust residual sigma, so a
    adaptive_max_m: float = 0.08   # noisy lidar does not lose its own good points (capped)


@dataclass
class MatchResult:
    pose: Pose
    ok: bool
    reason: str
    n_points: int
    n_inliers: int
    rms: float
    cov: np.ndarray = field(default_factory=lambda: np.eye(3))
    iterations: int = 0

    @property
    def sigma_xy(self) -> float:
        return float(math.sqrt(max(np.linalg.eigvalsh(self.cov[:2, :2]).max(), 0.0)))

    @property
    def sigma_yaw(self) -> float:
        return float(math.sqrt(max(self.cov[2, 2], 0.0)))

    @property
    def quality(self) -> float:
        """0..1 score for the health topic: more inliers and a tighter fit score higher."""
        if not self.ok:
            return 0.0
        return float(min(1.0, self.n_inliers / 150.0) * max(0.0, 1.0 - self.rms / 0.02))

    def summary(self) -> dict:
        return {"x": round(self.pose[0], 4), "y": round(self.pose[1], 4),
                "yaw_deg": round(math.degrees(self.pose[2]), 2), "ok": self.ok,
                "reason": self.reason, "n_points": self.n_points, "n_inliers": self.n_inliers,
                "rms_m": round(self.rms, 4), "sigma_xy_m": round(self.sigma_xy, 4),
                "sigma_yaw_deg": round(math.degrees(self.sigma_yaw), 3)}


def scan_to_points(ranges, angle_min: float, angle_increment: float,
                   laser: tuple[float, float, float] = (0.061, 0.0, 0.0),
                   range_min: float = 0.12, range_max: float = 12.0,
                   time_increment: float = 0.0, twist: tuple[float, float] = (0.0, 0.0),
                   stride: int = 1) -> np.ndarray:
    """LaserScan ranges -> (N, 2) points in base_link at the scan stamp.

    Returns closer than range_min (the C1's 12 cm filter) or not finite are dropped.
    If time_increment and the robot's (v, w) are given, each point is moved back to
    where it would be seen from the pose at the stamp (de-skew): at 0.15 m/s a 0.1 s
    sweep otherwise smears the scan by 1.5 cm."""
    r = np.asarray(ranges, dtype=float)
    idx = np.arange(r.size)
    keep = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    if stride > 1:
        keep &= (idx % stride) == 0
    r, idx = r[keep], idx[keep]
    a = angle_min + idx * angle_increment + laser[2]
    pts = np.column_stack([laser[0] + r * np.cos(a), laser[1] + r * np.sin(a)])
    v, w = twist
    if time_increment > 0 and (abs(v) > 1e-6 or abs(w) > 1e-6):
        t = idx * time_increment
        dth = w * t
        # robot displacement from the stamp to the time of each ray (arc approximated
        # by its midpoint heading); point_stamp = T(delta) * point_ray
        dx = v * t * np.cos(dth / 2)
        dy = v * t * np.sin(dth / 2)
        c, s = np.cos(dth), np.sin(dth)
        px, py = pts[:, 0].copy(), pts[:, 1].copy()
        pts = np.column_stack([dx + c * px - s * py, dy + s * px + c * py])
    return pts


def _nearest(q: np.ndarray, segs: np.ndarray):
    """For each point: distance to the nearest segment, that segment's unit normal and start."""
    a = segs[:, 0:2]
    d = segs[:, 2:4] - a
    L2 = np.maximum((d * d).sum(axis=1), 1e-12)
    rel = q[:, None, :] - a[None, :, :]                       # (N, M, 2)
    t = np.clip((rel * d[None]).sum(axis=2) / L2[None], 0.0, 1.0)
    diff = rel - t[..., None] * d[None]
    dist = np.hypot(diff[..., 0], diff[..., 1])
    j = dist.argmin(axis=1)
    n = np.column_stack([-d[j, 1], d[j, 0]]) / np.sqrt(L2[j])[:, None]
    return dist[np.arange(q.shape[0]), j], n, a[j]


def match(points: np.ndarray, segs: np.ndarray, guess: Pose,
          params: IcpParams | None = None) -> MatchResult:
    """Align base_link points to the map segments, starting at guess (map pose of base_link)."""
    p = params or IcpParams()
    n_pts = int(points.shape[0])
    if n_pts == 0 or segs.shape[0] == 0:
        return MatchResult(guess, False, "no scan points" if n_pts == 0 else "no map segments",
                           n_pts, 0, float("inf"))
    x, y, th = guess
    info = np.eye(3)
    rms = float("inf")
    n_in = 0
    it = 0
    robust_sigma = 0.0
    for it in range(p.max_iter):
        thr = p.schedule[min(it, len(p.schedule) - 1)]
        if it >= len(p.schedule) - 1 and robust_sigma > 0:
            thr = min(max(thr, p.adaptive_k * robust_sigma), p.adaptive_max_m)
        c, s = math.cos(th), math.sin(th)
        q = points @ np.array([[c, s], [-s, c]]) + np.array([x, y])
        dist, nrm, a = _nearest(q, segs)
        inl = dist < thr
        n_in = int(inl.sum())
        if n_in < 6:
            return MatchResult((x, y, th), False, f"only {n_in} scan points near the mapped "
                               "faces", n_pts, n_in, float("inf"), iterations=it + 1)
        qi, ni, ai = q[inl], nrm[inl], a[inl]
        r = ((qi - ai) * ni).sum(axis=1)
        w = np.where(np.abs(r) < p.huber_m, 1.0, p.huber_m / np.maximum(np.abs(r), 1e-12))
        rel = qi - np.array([x, y])
        J = np.column_stack([ni[:, 0], ni[:, 1], ni[:, 0] * -rel[:, 1] + ni[:, 1] * rel[:, 0]])
        info = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ r
        try:
            delta = -np.linalg.solve(info + 1e-9 * np.eye(3), g)
        except np.linalg.LinAlgError:
            return MatchResult((x, y, th), False, "singular fit", n_pts, n_in, float("inf"))
        # rotate about the robot position, then shift
        x, y, th = x + delta[0], y + delta[1], wrap(th + delta[2])
        rms = float(math.sqrt((w * r * r).sum() / w.sum()))
        robust_sigma = 1.4826 * float(np.median(np.abs(r)))
        small = abs(delta[0]) < 1e-5 and abs(delta[1]) < 1e-5 and abs(delta[2]) < 1e-5
        if small and it >= len(p.schedule) - 1:
            break
    sigma2 = max(rms, p.min_sigma_m) ** 2 * p.cov_inflation
    try:
        cov = sigma2 * np.linalg.inv(info + 1e-9 * np.eye(3))
    except np.linalg.LinAlgError:
        cov = np.eye(3)
    res = MatchResult((x, y, th), True, "ok", n_pts, n_in, rms, cov, it + 1)
    if n_in < p.min_inliers:
        res.ok, res.reason = False, f"only {n_in} points on mapped faces (need {p.min_inliers})"
    elif rms > p.max_rms_m:
        res.ok, res.reason = False, f"fit residual {rms * 100:.1f} cm is above {p.max_rms_m * 100:.1f} cm"
    elif res.sigma_xy > p.max_sigma_xy_m:
        res.ok, res.reason = False, (f"degenerate geometry: position sigma {res.sigma_xy * 100:.1f} cm "
                                     "(the visible faces do not fix both directions)")
    return res


def match_multistart(points: np.ndarray, segs: np.ndarray, guess: Pose,
                     xy_offsets=(0.0, -0.06, 0.06), yaw_offsets_deg=(0.0, -6.0, 6.0),
                     params: IcpParams | None = None) -> tuple[MatchResult, list[MatchResult]]:
    """Run match() from a small grid of starts around guess; best = most inliers, then lowest rms."""
    results = []
    for dx in xy_offsets:
        for dy in xy_offsets:
            for dyaw in yaw_offsets_deg:
                start = (guess[0] + dx, guess[1] + dy, wrap(guess[2] + math.radians(dyaw)))
                results.append(match(points, segs, start, params))
    ok = [r for r in results if r.ok] or results
    best = max(ok, key=lambda r: (r.n_inliers, -r.rms))
    return best, results
