"""Which line is being drawn, the missing-line monitor (VS-4), and the
per-line camera summary (VS-5). No ROS imports.

Claude-written (2026-11-20).

Missing-line rule (VS-4): while the pen is down, count the distance traveled
since the camera last saw the line. The camera sits behind the pen, so the
first `grace_m` after pen-down (the pen-to-camera distance plus 1 cm) is not
counted: the fresh ink has not reached the camera yet. If the count passes
`missing_limit_m` (5 cm), raise the alarm; it stays raised until the pen goes
up. Frames that never arrive count as "not seen", so a dead camera also trips
the alarm.

Summary (VS-5): from pen-down to pen-up, keep every reading. At pen-up, report
how often the line was seen, the offset statistics against the planned line,
and the straightness of the measured ink centers in the map frame (largest
perpendicular distance from their own best-fit line). These points use the
estimated pose, so localization noise adds to the measured straightness.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field

import numpy as np

from .geometry import Mission, Pose2D, wrap_line_angle

PEN_DOWN = 1


def select_planned_line(mission: Mission | None, pose: Pose2D, pen_xy_robot: tuple,
                        max_dist_m: float = 0.05, max_angle_deg: float = 25.0):
    """The mission line piece the pen is on: (line id, start, end) in the map, or None.

    Picks the nearest piece within max_dist_m of the pen tip whose direction is
    within max_angle_deg of the robot's heading (either way along it).
    """
    if mission is None:
        return None
    pen = pose.to_map(np.asarray(pen_xy_robot, dtype=float))[0]
    best, best_d = None, max_dist_m
    for line_id, a, b in mission.line_segments():
        ab = b - a
        L2 = float(ab @ ab)
        if L2 < 1e-9:
            continue
        t = float(np.clip((pen - a) @ ab / L2, 0.0, 1.0))
        d = float(np.hypot(*(a + t * ab - pen)))
        ang = abs(math.degrees(wrap_line_angle(math.atan2(ab[1], ab[0]) - pose.yaw)))
        if d <= best_d and ang <= max_angle_deg:
            best, best_d = (line_id, a, b), d
    return best


def planned_in_pen_frame(pose: Pose2D, pen_xy_robot: tuple, a_map, b_map):
    """A map line (a, b) as (point, direction) in the pen frame, mm."""
    pen = np.asarray(pen_xy_robot, dtype=float)
    pa, pb = (pose.to_robot(np.vstack((a_map, b_map))) - pen) * 1000.0
    d = pb - pa
    return pa, d / max(np.linalg.norm(d), 1e-12)


def pen_mm_to_map(pose: Pose2D, pen_xy_robot: tuple, q_mm) -> np.ndarray:
    """A pen-frame point (mm) to the map frame (m)."""
    robot = np.asarray(pen_xy_robot, dtype=float) + np.asarray(q_mm, dtype=float) / 1000.0
    return pose.to_map(robot)[0]


@dataclass
class Reading:
    stamp: float
    present: bool
    offset_mm: float
    angle_deg: float
    ink_xy: tuple | None
    line_id: str | None
    travel_m: float
    width_mm: float = float("nan")
    darkness: float = float("nan")
    axis_offset_mm: float = float("nan")   # ink left (+) of the robot's own axis through the pen
    fill: float = float("nan")             # share of the line's stretch in view that has ink


@dataclass
class LineMonitor:
    missing_limit_m: float = 0.05
    grace_m: float = 0.05              # pen-to-camera distance + 1 cm (node sets it from
                                       # camera_down.yaml: 0.134 m on the CAD robot)
    # The camera rides behind the pen, so at pen-up it has not yet seen the end of the stroke.
    # The car then rolls on with the pen up (2026-11-30), and frames keep counting for tail_m of
    # travel after pen-up: the camera distance minus half the view, so the view stays wholly on
    # the stroke (the node sets it). 0 = the summary is made at pen-up, as before.
    tail_m: float = 0.0
    tail_stall_s: float = 4.0          # no progress this long after pen-up: the car is not rolling on
    tail_max_s: float = 12.0           # whatever happens, the summary comes this long after pen-up
    tail_turn_deg: float = 12.0        # the car turned away: the camera has left the stroke
    pen_down: bool = False
    tail: bool = False                 # between pen-up and the summary
    travel_m: float = 0.0              # since this pen-down, the roll-on included
    stroke_m: float = 0.0              # travel at pen-up
    last_seen_travel_m: float = 0.0
    alarm: bool = False
    max_missing_m: float = 0.0
    readings: list = field(default_factory=list)
    _last_xy: tuple | None = None
    _last_yaw: float | None = None
    _down_stamp: float = 0.0
    _up_stamp: float = 0.0
    _up_yaw: float | None = None
    _alarm_at_up: bool = False
    _turned: bool = False
    _progress: tuple = (0.0, 0.0)      # (stamp, travel) of the last forward progress in the tail

    # ----- inputs -----

    def update_pen(self, pen_state: int, stamp: float) -> dict | None:
        """Feed /pico/drive/status pen_state. Returns the stroke's summary when it is ready: at
        pen-up, or with tail_m > 0 once the car has rolled on far enough (or is evidently not
        going to: it stands, turns away, or puts the pen down again)."""
        down = pen_state == PEN_DOWN
        summary = None
        if self.tail and (down or self._tail_over(stamp)):
            summary = self.summary(stamp)
            self.tail = False
        if down and not self.pen_down:
            self._start(stamp)
        elif not down and self.pen_down:
            self.pen_down = False
            self.stroke_m = self.travel_m
            self._alarm_at_up, self.alarm = self.alarm, False
            if self.tail_m > 0.0:
                self.tail = True
                self._up_stamp, self._up_yaw, self._turned = stamp, self._last_yaw, False
                self._progress = (stamp, self.travel_m)
            else:
                summary = self.summary(stamp)
        return summary

    def _tail_over(self, stamp: float) -> bool:
        if self.travel_m - self.stroke_m >= self.tail_m or self._turned:
            return True
        if stamp - self._up_stamp >= self.tail_max_s:
            return True
        if self.travel_m - self._progress[1] >= 0.005:
            self._progress = (stamp, self.travel_m)
            return False
        return stamp - self._progress[0] >= self.tail_stall_s

    def update_odom(self, x: float, y: float, yaw: float | None = None) -> None:
        """Feed the robot position (any frame) and, if known, its heading (rad); counts travel
        while the pen is down and during the roll-on after it."""
        if (self.pen_down or self.tail) and self._last_xy is not None:
            self.travel_m += math.hypot(x - self._last_xy[0], y - self._last_xy[1])
        self._last_xy = (x, y)
        if yaw is not None:
            if self.tail and self._up_yaw is not None:
                turned = math.atan2(math.sin(yaw - self._up_yaw), math.cos(yaw - self._up_yaw))
                if abs(turned) > math.radians(self.tail_turn_deg):
                    self._turned = True
            self._last_yaw = yaw
        self._check()

    def update_check(self, stamp: float, present: bool, offset_mm: float = float("nan"),
                     angle_deg: float = float("nan"), ink_xy=None,
                     line_id: str | None = None, width_mm: float = float("nan"),
                     darkness: float = float("nan"), axis_offset_mm: float = float("nan"),
                     fill: float = float("nan")) -> None:
        """Feed one /line_check result."""
        if not (self.pen_down or self.tail):
            return
        if self.tail and (self._turned or self.travel_m - self.stroke_m > self.tail_m):
            return                      # past the end of the stroke, or looking elsewhere
        if present and self.pen_down:
            self.last_seen_travel_m = self.travel_m
        self.readings.append(Reading(stamp, present, offset_mm, angle_deg,
                                     None if ink_xy is None else tuple(map(float, ink_xy)),
                                     line_id, self.travel_m, width_mm, darkness, axis_offset_mm,
                                     fill))
        self._check()

    # ----- state -----

    def _start(self, stamp: float) -> None:
        self.pen_down = True
        self.tail = False
        self._alarm_at_up = False
        self.stroke_m = 0.0
        self.travel_m = 0.0
        self.last_seen_travel_m = 0.0
        self.alarm = False
        self.max_missing_m = 0.0
        self.readings = []
        self._down_stamp = stamp

    def missing_m(self) -> float:
        """Travel without the line in view, not counting the grace distance."""
        if not self.pen_down:
            return 0.0
        start = max(self.last_seen_travel_m, self.grace_m)
        return max(0.0, self.travel_m - start)

    def _check(self) -> None:
        m = self.missing_m()
        self.max_missing_m = max(self.max_missing_m, m)
        if self.missing_limit_m > 0.0 and m > self.missing_limit_m:
            self.alarm = True                 # missing_limit_m <= 0: no live alarm, summary only

    def status(self) -> dict:
        return {"pen_down": self.pen_down, "missing": self.alarm,
                "missing_m": round(self.missing_m(), 4), "travel_m": round(self.travel_m, 4),
                "limit_m": self.missing_limit_m}

    def summary(self, stamp: float) -> dict:
        """Per-line camera summary (VS-5) for the readings since pen-down."""
        rs = self.readings
        seen = [r for r in rs if r.present and math.isfinite(r.offset_mm)]
        ids = Counter(r.line_id for r in rs if r.line_id)
        out = {
            "source": "downward_camera",
            "line_id": ids.most_common(1)[0][0] if ids else None,
            "start_stamp": round(self._down_stamp, 3), "end_stamp": round(stamp, 3),
            "travel_m": round(self.stroke_m, 4), "frames": len(rs),
            "frames_present": len(seen),
            "present_fraction": round(len(seen) / len(rs), 3) if rs else 0.0,
            "max_missing_m": round(self.max_missing_m, 4),
            "missing_alarm": self.alarm or self._alarm_at_up,
        }
        if self.tail_m > 0.0:
            # How far the car rolled on after pen-up while the camera was still on the stroke,
            # and how much of the stroke's end the camera therefore did not get to see.
            rolled = min(max(0.0, self.travel_m - self.stroke_m), self.tail_m)
            out["roll_on_m"] = round(rolled, 4)
            out["end_not_seen_m"] = round(self.tail_m - rolled, 4)
        if seen:
            off = np.array([r.offset_mm for r in seen])
            ang = np.array([r.angle_deg for r in seen])
            out.update({"offset_mm_mean": round(float(off.mean()), 2),
                        "offset_mm_median": round(float(np.median(off)), 2),
                        "offset_mm_std": round(float(off.std()), 2),
                        "offset_mm_max_abs": round(float(np.abs(off).max()), 2),
                        "angle_deg_mean": round(float(ang.mean()), 3)})
        # Scores for judging the stroke after it is drawn (2026-11-30). They need no map pose.
        # Coverage by distance: the part of the travel, once the camera has reached the ink,
        # over which the frames showed a line (frames are not evenly spaced in distance).
        watched = [r for r in rs if self.grace_m <= r.travel_m <= self.stroke_m + self.tail_m + 1e-9]
        if len(watched) >= 2:
            total = watched[-1].travel_m - watched[0].travel_m
            covered = sum(b.travel_m - a.travel_m for a, b in zip(watched, watched[1:]) if a.present)
            out["watched_m"] = round(total, 4)
            out["coverage"] = round(covered / total, 3) if total > 1e-6 else None
        # Ink fill by distance (2026-11-30): like coverage, but each frame counts with the share
        # of its view that has ink, so gaps shorter than the view show up too.
        judged = [r for r in watched if math.isfinite(r.fill)]
        if len(judged) >= 2:
            dist = np.diff([r.travel_m for r in judged])
            vals = np.array([r.fill for r in judged])
            moved = float(dist.sum())
            out["ink_fill"] = round(float((dist * vals[:-1]).sum() / moved), 3) if moved > 1e-6 \
                else round(float(vals.mean()), 3)
            out["ink_fill_min"] = round(float(vals.min()), 3)
        for key, name in (("width_mm", "width_mm"), ("darkness", "darkness")):
            vals = np.array([getattr(r, key) for r in seen if math.isfinite(getattr(r, key))])
            if len(vals):
                out[name + "_mean"] = round(float(vals.mean()), 3)
                out[name + "_std"] = round(float(vals.std()), 3)
        axis = np.array([r.axis_offset_mm for r in seen if math.isfinite(r.axis_offset_mm)])
        if len(axis) >= 3:
            # Waviness: how far the ink, seen one pen-to-camera distance behind the pen, sits
            # from the robot's own straight-ahead line. Zero for a straight stroke.
            out["waviness_rms_mm"] = round(float(axis.std()), 3)
            out["waviness_max_mm"] = round(float(np.abs(axis - axis.mean()).max()), 3)
            out["axis_offset_mean_mm"] = round(float(axis.mean()), 3)
        pts = np.array([r.ink_xy for r in seen if r.ink_xy is not None])
        if len(pts) >= 3:
            c = pts.mean(axis=0)
            _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
            normal = np.array([-vt[0][1], vt[0][0]])
            resid = (pts - c) @ normal
            along = (pts - c) @ vt[0]
            out.update({"straightness_mm": round(1000 * float(np.abs(resid).max()), 2),
                        "straightness_rms_mm": round(1000 * float(resid.std()), 2),
                        "measured_length_m": round(float(along.max() - along.min()), 4)})
        else:
            out["straightness_mm"] = None
        return out
