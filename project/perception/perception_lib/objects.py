"""Unexpected-object detector (SF-1 to SF-4): the logic, without ROS.

Claude-written (2026-11-20). One call per lidar scan:

1. Every return is moved to the map frame with the robot's map pose and the
   lidar's mounting offset.
2. A return is "explained" if it lies within a tolerance of a mapped wall,
   box or landmark edge (or inside one), or outside the drawing bounds. The
   tolerance grows with range, because a heading error moves far returns more.
3. Unexplained returns are grouped into clusters (single linkage).
4. Clusters are tracked from scan to scan by nearest centroid. A track seen in
   `confirm_scans` consecutive scans is an unexpected object; inside the 20 cm
   safety margin, `margin_confirm_scans` scans are enough (SF-4).
5. A track whose centroid moves faster than `moving_speed_mps` over a full window of
   `moving_window_scans` scans is a person (SF-3).
6. Only objects in the planned path corridor ahead (footprint + 20 cm, up to
   0.6 m beyond the front) or inside the safety margin anywhere are reported.
7. The stop request is on while anything is reported, for `clear_hold_s` after
   it goes, and for `person_clear_s` (3 s) after a person was last seen.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .geometry import (Mission, Pose2D, distance_to_rectangle, point_segment_distances, wrap_angle,
                       points_in_polygon, polyline_distance_ahead)
from .offsets import Footprint, Offset


@dataclass
class DetectorConfig:
    explain_tol_m: float = 0.05        # localization error budget at zero range
    explain_tol_per_m: float = 0.02    # extra per meter of range (about 1 deg of heading)
    range_min_m: float = 0.12          # the C1 returns under 12 cm are dropped anyway
    range_max_m: float = 6.0
    bounds_margin_m: float = 0.0       # shrink the drawing bounds by this much
    cluster_gap_m: float = 0.06        # returns closer than this join one cluster
    min_cluster_points: int = 3        # fewer points = noise
    assoc_dist_m: float = 0.30         # a walking person moves ~15 cm per scan
    confirm_scans: int = 3             # SF-1
    margin_confirm_scans: int = 1      # SF-4: inside the margin, stop on the first scan
    max_missed_scans: int = 3          # a confirmed track survives short dropouts
    # A person: the centroid moves faster than moving_speed_mps, judged over a full window of
    # moving_window_scans scans (1 s). W8, 2026-11-21: it was 0.15 m/s over 3 scans (0.2 s),
    # so a 3 cm shift of a static box's visible-face centroid while the robot drove past it
    # latched the box as a person in live S3 (replay of run 20261121T180720Z_sim_S3_02), and
    # S4's person walks at 0.15 m/s, the old threshold itself. Over 1 s the box's centroid
    # moved < 8 cm in the replays; the walking person moves 15 cm.
    moving_speed_mps: float = 0.08
    moving_window_scans: int = 10
    # While the robot turns faster than this, a static object's centroid seems to move (the
    # scan is not de-skewed and the pose lags the sweep): in sim a box was latched as a person
    # at a 0.6 rad/s turn. Centroid speeds are not judged then (W7, 2026-11-21).
    moving_max_turn_rate: float = 0.2  # rad/s
    corridor_extra_m: float = 0.20     # SF-1 (rev. 2026-11-21): footprint plus 20 cm, = SF-4
    lookahead_m: float = 0.60          # SF-1: up to 0.6 m ahead
    safety_margin_m: float = 0.20      # SF-4
    person_clear_s: float = 3.0        # SF-3
    clear_hold_s: float = 0.5          # keep the stop this long after a box disappears
    max_pose_age_s: float = 0.5        # older pose = cannot tell map from object


@dataclass
class Cluster:
    points: np.ndarray                 # (N, 2) map frame
    centroid: np.ndarray
    size_m: float
    distance_m: float                  # footprint to nearest point
    in_corridor: bool
    in_margin: bool


@dataclass
class Track:
    id: str
    cluster: Cluster
    hits: int = 1
    misses: int = 0
    confirmed: bool = False
    moving: bool = False
    history: deque = field(default_factory=lambda: deque(maxlen=10))


@dataclass
class DetectorOutput:
    objects: list                      # contract dicts for /objects/unexpected
    stop: bool
    reason: str
    status: dict


def object_dict(track_id: str, centroid, size_m: float, moving: bool,
                distance_m: float) -> dict:
    """One /objects/unexpected entry, exactly the section 6.1 keys."""
    return {"id": track_id, "x": round(float(centroid[0]), 3),
            "y": round(float(centroid[1]), 3), "size_m": round(float(size_m), 3),
            "moving": bool(moving), "distance_m": round(float(distance_m), 3)}


class UnexpectedObjectDetector:
    def __init__(self, mission: Mission | None, lidar: Offset, footprint: Footprint,
                 config: DetectorConfig | None = None):
        self.mission = mission
        self.lidar = lidar
        self.fp = footprint
        self.cfg = config or DetectorConfig()
        self.tracks: list[Track] = []
        self._next_id = 1
        self._last_reported_stamp: float | None = None
        self._person: dict | None = None          # last person entry and when seen
        self._person_seen_stamp: float | None = None

    # ----- step 1-2: returns in the map frame, explained or not -----

    def scan_to_map(self, ranges, angle_min: float, angle_inc: float,
                    pose: Pose2D) -> tuple[np.ndarray, np.ndarray]:
        """Valid returns as map points, with their ranges."""
        r = np.asarray(ranges, dtype=float)
        ang = angle_min + angle_inc * np.arange(len(r))
        ok = np.isfinite(r) & (r >= self.cfg.range_min_m) & (r <= self.cfg.range_max_m)
        r, ang = r[ok], ang[ok] + self.lidar.yaw
        pts_robot = np.column_stack((self.lidar.x + r * np.cos(ang),
                                     self.lidar.y + r * np.sin(ang)))
        return pose.to_map(pts_robot), r

    def unexplained_mask(self, pts_map: np.ndarray, ranges: np.ndarray) -> np.ndarray:
        """True for returns that the map does not explain."""
        if self.mission is None:
            return np.ones(len(pts_map), dtype=bool)
        tol = self.cfg.explain_tol_m + self.cfg.explain_tol_per_m * ranges
        far_from_map = point_segment_distances(pts_map, self.mission.map_segments) > tol
        inside_shape = np.zeros(len(pts_map), dtype=bool)
        for poly in self.mission.polygons:
            inside_shape |= points_in_polygon(pts_map, poly)
        in_bounds = self.mission.in_bounds(pts_map, self.cfg.bounds_margin_m)
        return far_from_map & ~inside_shape & in_bounds

    # ----- step 3: clusters -----

    def cluster(self, pts: np.ndarray) -> list[np.ndarray]:
        """Single-linkage clusters of points closer than cluster_gap_m."""
        n = len(pts)
        if n == 0:
            return []
        d2 = ((pts[:, None, :] - pts[None, :, :]) ** 2).sum(axis=2)
        near = d2 <= self.cfg.cluster_gap_m ** 2
        label = np.full(n, -1)
        groups = []
        for seed in range(n):
            if label[seed] >= 0:
                continue
            label[seed] = len(groups)
            stack, members = [seed], [seed]
            while stack:
                i = stack.pop()
                for j in np.nonzero(near[i] & (label < 0))[0]:
                    label[j] = label[seed]
                    stack.append(j)
                    members.append(j)
            groups.append(pts[members])
        return [g for g in groups if len(g) >= self.cfg.min_cluster_points]

    def describe(self, pts: np.ndarray, pose: Pose2D, path) -> Cluster:
        """Centroid, size, distance and corridor flags of one cluster."""
        fp, cfg = self.fp, self.cfg
        pts_robot = pose.to_robot(pts)
        dist = float(distance_to_rectangle(pts_robot, fp.x_min, fp.x_max,
                                           fp.y_min, fp.y_max).min())
        half = fp.half_width + cfg.corridor_extra_m
        reach = fp.x_max + cfg.lookahead_m
        if path is not None and len(path) == 1:
            # Turning in place: the footprint over the rest of the turn, plus 20 cm. (Until
            # 2026-11-28 this fell through to "straight ahead", so a turn swept that corridor
            # across the sheet and stopped for objects off the route.)
            in_corridor = self.turn_hits(pts_robot, pose, path[0])
        elif path is not None and len(path) >= 2:
            d_path = polyline_distance_ahead(pts, path, np.array([pose.x, pose.y]), reach)
            in_corridor = bool((d_path <= half).any())
        else:
            # No plan given: assume the robot drives straight ahead.
            in_corridor = bool(((pts_robot[:, 0] >= 0.0) & (pts_robot[:, 0] <= reach)
                                & (np.abs(pts_robot[:, 1]) <= half)).any())
        size = float(np.sqrt(((pts[:, None] - pts[None, :]) ** 2).sum(axis=2).max()))
        return Cluster(points=pts, centroid=pts.mean(axis=0), size_m=size,
                       distance_m=dist, in_corridor=in_corridor,
                       in_margin=dist < cfg.safety_margin_m)

    def turn_hits(self, pts_robot: np.ndarray, pose: Pose2D, goal) -> bool:
        """Does the footprint, turned from here to the goal heading (goal[2], the short way),
        come within corridor_extra_m of a point? Without a goal heading: anywhere round."""
        fp = self.fp
        if len(goal) < 3:
            arcs = [(-math.pi, math.pi)]
        else:
            d = wrap_angle(goal[2] - pose.yaw)
            arcs = [(min(d, 0.0), max(d, 0.0))]
            if abs(d) > math.radians(170):      # nearly opposite: it may go either way round
                arcs = [(-math.pi, math.pi)]
        for lo, hi in arcs:
            n = max(2, int(math.ceil((hi - lo) / math.radians(2.0))) + 1)
            for a in np.linspace(lo, hi, n):
                c, s = math.cos(a), math.sin(a)     # the points as seen after turning by a
                q = np.column_stack((c * pts_robot[:, 0] + s * pts_robot[:, 1],
                                     -s * pts_robot[:, 0] + c * pts_robot[:, 1]))
                if (distance_to_rectangle(q, fp.x_min, fp.x_max, fp.y_min, fp.y_max)
                        < self.cfg.corridor_extra_m).any():
                    return True
        return False

    # ----- step 4-5: tracking -----

    def _associate(self, clusters: list[Cluster], stamp: float) -> None:
        unmatched = list(range(len(clusters)))
        for track in sorted(self.tracks, key=lambda t: -t.hits):
            best, best_d = None, self.cfg.assoc_dist_m
            for k in unmatched:
                d = float(np.hypot(*(clusters[k].centroid - track.cluster.centroid)))
                if d < best_d:
                    best, best_d = k, d
            if best is None:
                track.misses += 1
                continue
            unmatched.remove(best)
            track.cluster = clusters[best]
            track.hits += 1
            track.misses = 0
            track.history.append((stamp, clusters[best].centroid.copy()))
        for k in unmatched:
            t = Track(id=f"U{self._next_id}", cluster=clusters[k])
            t.history.append((stamp, clusters[k].centroid.copy()))
            self._next_id += 1
            self.tracks.append(t)
        # Unconfirmed tracks must be seen in consecutive scans; confirmed ones
        # may drop out for a few scans (a leg hidden behind the other leg).
        self.tracks = [t for t in self.tracks
                       if t.misses == 0 or (t.confirmed and t.misses <= self.cfg.max_missed_scans)]

    def _update_flags(self, track: Track) -> None:
        cfg = self.cfg
        needed = cfg.margin_confirm_scans if track.cluster.in_margin else cfg.confirm_scans
        if track.hits >= needed:
            track.confirmed = True
        hist = list(track.history)[-cfg.moving_window_scans:]
        if len(hist) >= max(cfg.moving_window_scans, 2):      # a full window, not 2 noisy scans
            dt = hist[-1][0] - hist[0][0]
            if dt > 1e-3:
                speed = float(np.hypot(*(hist[-1][1] - hist[0][1]))) / dt
                if speed > cfg.moving_speed_mps:
                    track.moving = True       # latched for the track's lifetime

    # ----- main entry -----

    def process_scan(self, stamp: float, ranges, angle_min: float, angle_inc: float,
                     pose: Pose2D | None, pose_stamp: float | None = None,
                     path=None, turn_rate: float = 0.0) -> DetectorOutput:
        """Run one scan. stamp and pose_stamp are seconds on the same clock; turn_rate is the
        robot's own yaw rate (rad/s), from the pose message's twist."""
        cfg = self.cfg
        if pose is None or (pose_stamp is not None and stamp - pose_stamp > cfg.max_pose_age_s):
            # Without a fresh pose the map cannot explain anything: stop.
            return DetectorOutput([], True, "no fresh map pose",
                                  {"tracks": len(self.tracks), "pose_ok": False})
        pts, r = self.scan_to_map(ranges, angle_min, angle_inc, pose)
        mask = self.unexplained_mask(pts, r)
        clusters = [self.describe(c, pose, path) for c in self.cluster(pts[mask])]
        self._associate(clusters, stamp)
        if abs(turn_rate) > cfg.moving_max_turn_rate:
            for t in self.tracks:                 # speeds start again after the turn
                while len(t.history) > 1:
                    t.history.popleft()

        reported = []
        person_now = False
        for t in self.tracks:
            if t.misses == 0:
                self._update_flags(t)
            c = t.cluster
            if t.confirmed and t.misses == 0 and (c.in_corridor or c.in_margin):
                reported.append(object_dict(t.id, c.centroid, c.size_m, t.moving, c.distance_m))
                if t.moving:
                    person_now = True
                    self._person = {"id": t.id, "centroid": c.centroid.copy(),
                                    "size_m": c.size_m}
                    self._person_seen_stamp = stamp
        if reported:
            self._last_reported_stamp = stamp

        # SF-3: a person keeps the stop on until the path has been clear for 3 s.
        person_wait = 0.0
        if self._person_seen_stamp is not None:
            person_wait = cfg.person_clear_s - (stamp - self._person_seen_stamp)
            if person_wait > 0:
                if not any(o["moving"] for o in reported):
                    p = self._person
                    d = float(distance_to_rectangle(pose.to_robot(p["centroid"]), self.fp.x_min,
                                                    self.fp.x_max, self.fp.y_min,
                                                    self.fp.y_max)[0])
                    reported.append(object_dict(p["id"], p["centroid"], p["size_m"], True, d))
            else:
                self._person, self._person_seen_stamp, person_wait = None, None, 0.0

        held = (self._last_reported_stamp is not None
                and stamp - self._last_reported_stamp < cfg.clear_hold_s)
        stop = bool(reported) or held
        if any(o["moving"] for o in reported):
            reason = ("person in path" if person_now
                      else f"person gone: path must stay clear {person_wait:.1f} s more")
        elif reported:
            reason = "unexpected object in path" if any(
                self._in_corridor_by_id(o["id"]) for o in reported) else "object inside 20 cm margin"
        elif held:
            reason = "path just cleared (hold)"
        else:
            reason = "clear"
        status = {"tracks": len(self.tracks), "unexplained_returns": int(mask.sum()),
                  "clusters": len(clusters), "pose_ok": True,
                  "person_clear_in_s": round(max(person_wait, 0.0), 2)}
        return DetectorOutput(reported, stop, reason, status)

    def _in_corridor_by_id(self, track_id: str) -> bool:
        for t in self.tracks:
            if t.id == track_id:
                return t.cluster.in_corridor
        return False
