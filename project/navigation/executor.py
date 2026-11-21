"""Motion executor: runs one planned line in closed loop on the map pose (NV-1 to NV-5, PL-2).

Claude-written (2026-11-20). No ROS: it talks to the robot through a RobotIO
object (ros_io.RosRobotIO on the car or in Gazebo, sim2d.SimIO in the tests), so
the same code runs everywhere.

execute_line(line_id) plans the line from the robot's CURRENT pose (so a transit
after an abort or a detour starts where the robot really is), then for each stroke:
  pen up -> transit legs (turn in place, drive) -> turn to the line heading ->
  approach on the line axis until the pen tip is at the start point, stop ->
  pen down, wait until the stage reports DOWN -> draw, pen-down resent every
  0.5 s -> stop when the pen tip's remaining distance (absolute pose) is ~0 ->
  pen up -> back off along the axis if the plan needs room to turn.
Abort (wheels stopped and pen up in the same tick, reason and progress reported):
  * a stop request (safety detector, agent, operator) - SF-2, SF-3;
  * no accepted localization update for more than 1 s while moving - LC-4;
  * the pen tip more than 15 mm off the line while drawing - NV-5;
  * the pen stage in fault, the pen not going down, the robot leaving the bounds,
    or a phase taking far longer than planned.
Refuse to start (LC-5): localization not healthy, or its position sigma above the
accuracy budget (AC-2: 2 sigma within 20 mm -> sigma 10 mm).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Protocol

from .follower import FollowerParams, axis_errors, follow_cmd, speed_cmd, turn_cmd
from .geometry import Point, Pose, body_point
from .planner import Planner

PEN_UP, PEN_DOWN, PEN_HOME = 0, 1, 2
PEN_STATE_UP, PEN_STATE_DOWN, PEN_STATE_MOVING, PEN_STATE_HOMING, PEN_STATE_NOT_HOMED, PEN_STATE_FAULT = range(6)


class RobotIO(Protocol):
    def now(self) -> float: ...
    def sleep(self, dt: float) -> None: ...
    def pose(self) -> Pose | None: ...                 # map pose of base_link (/odometry/global)
    def loc_age(self) -> float: ...                    # s since the last ACCEPTED lidar update
    def loc_sigma_xy(self) -> float: ...
    def loc_state(self) -> str: ...
    def cmd(self, v: float, w: float) -> None: ...     # /pico/cmd_vel
    def pen(self, cmd: int) -> None: ...               # /pico/pen/cmd
    def pen_state(self) -> int | None: ...             # /pico/drive/status[2]
    def stop_requested(self) -> str | None: ...        # /safety/stop true or silent > 1 s, agent stop
    def line_missing(self) -> bool: ...                # /line_check/missing (checked while drawing)
    def drive_problem(self) -> str | None: ...         # status age, battery (None = fine)
    def publish_path(self, points: list[Point]) -> None: ...   # /job/path (base_link, map frame)


@dataclass
class ExecParams:
    rate_hz: float = 20.0
    v_draw: float = 0.05             # NV-4
    v_transit: float = 0.15          # NV-4
    v_approach: float = 0.05
    pen_resend_s: float = 0.5        # PL-2: at least once a second (firmware lifts after 2 s)
    max_lateral_m: float = 0.015     # NV-5
    loc_silent_s: float = 1.0        # LC-4
    max_sigma_xy_m: float = 0.010    # LC-5
    pen_wait_s: float = 2.5          # time allowed for the stage to report DOWN / UP
    leg_tol_m: float = 0.003         # transit leg end tolerance: the last leg ends on the line
                                     # axis, so its error becomes the approach's lateral error
    bounds_slack_m: float = 0.05     # abort if base_link leaves the bounds by more
    timeout_factor: float = 3.0      # a phase may take this much longer than planned (+10 s)
    settle_s: float = 0.3


class Abort(Exception):
    def __init__(self, reason: str, code: str) -> None:
        super().__init__(reason)
        self.reason, self.code = reason, code


@dataclass
class StrokeLog:
    line_id: str
    index: int
    from_m: float
    to_m: float
    pen_start: Point
    pen_end: Point
    drawn_m: float = 0.0
    lateral: list[float] = field(default_factory=list)
    end_along_mm: float | None = None
    end_lateral_mm: float | None = None
    status: str = "pending"


class MotionExecutor:
    def __init__(self, io: RobotIO, planner: Planner, params: ExecParams | None = None,
                 follower: FollowerParams | None = None) -> None:
        self.io = io
        self.planner = planner
        self.p = params or ExecParams()
        self.f = follower or FollowerParams()
        self.pen_offset = planner.robot.pen
        self.done: set[str] = set()
        self.partial: dict[str, list[list[float]]] = {}
        self.pen_log: list[tuple[float, int]] = []      # (time, command) of every pen command
        self.max_silence = 0.0
        self.trace: list[dict] = []                     # optional per-tick log (tests)
        self.record_trace = False
        # The line being drawn and its stroke logs, readable from another thread while it
        # runs (W7, 2026-11-21: the agent logs progress so a killed agent can resume, AG-5).
        self.live: tuple[str, list] | None = None

    def drawn_intervals(self, line_id: str, logs: list | None = None) -> list[list[float]]:
        """Intervals [from_m, to_m] of the line drawn so far: earlier ones plus the strokes in
        `logs` (default: the line being drawn now)."""
        if logs is None:
            live = self.live
            logs = list(live[1]) if live and live[0] == line_id else []
        intervals = [list(iv) for iv in self.partial.get(line_id, [])]
        for lg in logs:
            if lg.drawn_m > 0.001:
                sign = 1.0 if lg.to_m >= lg.from_m else -1.0
                intervals.append(sorted([lg.from_m, round(lg.from_m + sign * lg.drawn_m, 4)]))
        return intervals

    # ----- small helpers -----------------------------------------------------
    def _pen(self, cmd: int) -> None:
        self.pen_log.append((self.io.now(), cmd))
        self.io.pen(cmd)

    def _halt(self) -> None:
        """Wheels stopped and pen up (every abort, every stop)."""
        self.io.cmd(0.0, 0.0)
        self._pen(PEN_UP)
        self.io.cmd(0.0, 0.0)

    def _pose(self) -> Pose:
        pose = self.io.pose()
        if pose is None:
            raise Abort("no localization pose", "localization")
        return pose

    def _checks(self, moving: bool, drawing_errs=None) -> None:
        why = self.io.stop_requested()
        if why:
            raise Abort(f"safety stop: {why}", "safety_stop")
        age = self.io.loc_age()
        if moving:
            self.max_silence = max(self.max_silence, age)
            if age > self.p.loc_silent_s:
                raise Abort(f"localization silent for {age:.2f} s (limit {self.p.loc_silent_s:.1f} s)",
                            "localization_silent")
        ps = self.io.pen_state()
        if ps == PEN_STATE_FAULT:
            raise Abort("pen stage reports a fault", "pen_fault")
        prob = self.io.drive_problem()
        if prob:
            raise Abort(prob, "drive")
        pose = self.io.pose()
        if pose is not None and not self.planner.m.in_bounds(pose[:2], self.p.bounds_slack_m):
            raise Abort(f"robot left the mission bounds at ({pose[0]:.2f}, {pose[1]:.2f})", "bounds")
        if drawing_errs is not None and self.io.line_missing():
            raise Abort("line check: no ink behind the pen for over 5 cm", "line_missing")
        if drawing_errs is not None and abs(drawing_errs.lateral) > self.p.max_lateral_m:
            raise Abort(f"pen tip {abs(drawing_errs.lateral) * 1000:.1f} mm off the line "
                        f"(limit {self.p.max_lateral_m * 1000:.0f} mm)", "lateral_error")

    def _tick(self) -> float:
        dt = 1.0 / self.p.rate_hz
        self.io.sleep(dt)
        return dt

    # ----- primitives --------------------------------------------------------
    def turn_to(self, target: float) -> None:
        t0 = self.io.now()
        p0 = self._pose()
        self.io.publish_path([(p0[0], p0[1])])
        held = 0.0
        while True:
            self._checks(moving=True)
            w, err = turn_cmd(self._pose()[2], target, self.f)
            if abs(err) < math.radians(self.f.turn_tol_deg):
                self.io.cmd(0.0, 0.0)
                held += 1.0 / self.p.rate_hz
                if held >= self.p.settle_s:
                    return
            else:
                held = 0.0
                self.io.cmd(0.0, w)
            if self.io.now() - t0 > 20.0:
                raise Abort("turn did not finish in 20 s", "timeout")
            self._tick()

    def drive_axis(self, a: Point, b: Point, offset: tuple[float, float], s_end: float,
                   v_max: float, tol: float, drawing: bool = False, log: StrokeLog | None = None) -> None:
        """Follow the line a->b with point `offset` until its s reaches s_end; stop on the pose."""
        pose0 = self._pose()
        e0 = axis_errors(pose0, a, b, offset, s_end)
        # /job/path: where base_link goes in this move (the object detector's corridor)
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        end_pt = body_point((a[0] + s_end * math.cos(h), a[1] + s_end * math.sin(h), h), -offset[0], -offset[1])
        self.io.publish_path([(pose0[0], pose0[1]), end_pt])
        limit = abs(e0.remaining) / max(v_max, 1e-3) * self.p.timeout_factor + 10.0
        t0 = self.io.now()
        v = 0.0
        last_pen = -1e9
        if drawing:
            self._pen(PEN_DOWN)
            last_pen = self.io.now()
        while True:
            pose = self._pose()
            e = axis_errors(pose, a, b, offset, s_end)
            pen_e = axis_errors(pose, a, b, self.pen_offset, s_end) if drawing else None
            self._checks(moving=True, drawing_errs=pen_e)
            if drawing and log is not None:
                log.lateral.append(pen_e.lateral)
                log.drawn_m = float(max(log.drawn_m, min(e.s, s_end)))
            if self.record_trace:
                self.trace.append({"t": self.io.now(), "pose": pose, "v": v, "drawing": drawing,
                                   "lat": e.lateral, "rem": e.remaining})
            if e.remaining <= tol:
                break
            if drawing and self.io.now() - last_pen >= self.p.pen_resend_s:
                self._pen(PEN_DOWN)
                last_pen = self.io.now()
            dt = 1.0 / self.p.rate_hz
            v = speed_cmd(v, v_max, e.remaining, dt, self.f)
            w = follow_cmd(pose, a, b, offset, v, self.f)
            self.io.cmd(v, w)
            if self.io.now() - t0 > limit:
                raise Abort(f"move along the axis took over {limit:.0f} s", "timeout")
            self._tick()
        self.io.cmd(0.0, 0.0)
        # keep the pen down (and the watchdog fed) while the robot settles
        t1 = self.io.now()
        while self.io.now() - t1 < self.p.settle_s:
            if drawing and self.io.now() - last_pen >= self.p.pen_resend_s:
                self._pen(PEN_DOWN)
                last_pen = self.io.now()
            self.io.cmd(0.0, 0.0)
            self._checks(moving=False)
            self._tick()

    def wait_pen(self, want: int, resend: int | None = None) -> bool:
        t0 = self.io.now()
        last = t0
        while self.io.now() - t0 < self.p.pen_wait_s:
            self._checks(moving=False)
            if self.io.pen_state() == want:
                return True
            if resend is not None and self.io.now() - last >= self.p.pen_resend_s:
                self._pen(resend)
                last = self.io.now()
            self.io.cmd(0.0, 0.0)
            self._tick()
        return self.io.pen_state() == want

    def transit(self, path: list[Point]) -> None:
        """Pen up, then for each leg: turn toward the leg end from the CURRENT pose, drive."""
        self._pen(PEN_UP)
        for b in path[1:]:
            pose = self._pose()
            if math.dist(pose[:2], b) <= self.p.leg_tol_m:
                continue
            self.turn_to(math.atan2(b[1] - pose[1], b[0] - pose[0]))
            pose = self._pose()
            a = (pose[0], pose[1])
            self.drive_axis(a, b, (0.0, 0.0), math.dist(a, b), self.p.v_transit, self.p.leg_tol_m)

    # ----- public API ----------------------------------------------------------
    def preflight(self) -> str | None:
        why = self.io.stop_requested()
        if why:
            return f"safety stop is active: {why}"
        if self.io.pose() is None:
            return "no localization pose (/odometry/global)"
        if self.io.loc_state() not in ("ok",):
            return f"localization state is '{self.io.loc_state()}'"
        if self.io.loc_age() > self.p.loc_silent_s:
            return f"no accepted localization update for {self.io.loc_age():.1f} s"
        if self.io.loc_sigma_xy() > self.p.max_sigma_xy_m:
            return (f"position uncertainty {self.io.loc_sigma_xy() * 1000:.0f} mm is above the "
                    f"{self.p.max_sigma_xy_m * 1000:.0f} mm budget (LC-5)")
        prob = self.io.drive_problem()
        if prob:
            return prob
        if self.io.pen_state() in (PEN_STATE_FAULT, PEN_STATE_NOT_HOMED):
            return f"pen stage not ready (state {self.io.pen_state()}); home it first"
        return None

    def execute_line(self, line_id: str) -> dict:
        t_start = self.io.now()
        line = self.planner.m.line(line_id)
        base = {"line_id": line_id, "status": "refused", "reason": "", "length_m": None,
                "drawn_m": 0.0, "drawn_intervals": self.partial.get(line_id, []), "strokes": []}
        if line is None:
            return {**base, "reason": f"unknown line id '{line_id}'"}
        base["length_m"] = round(line.length, 4)
        if line_id in self.done:
            return {**base, "reason": f"{line_id} is already done"}
        why = self.preflight()
        if why:
            self._halt()
            return {**base, "reason": why}
        pose = self.io.pose()
        plan = self.planner.plan(start=pose, done=sorted(self.done), partial=self.partial, only=[line_id])
        if not plan["jobs"]:
            reason = next((u["reason"] for u in plan["unplannable"] if u["line_id"] == line_id),
                          "nothing left to draw")
            return {**base, "reason": f"not plannable: {reason}"}
        job = plan["jobs"][0]
        logs: list[StrokeLog] = []
        self.live = (line_id, logs)
        self.max_silence = 0.0
        n_pen0 = len(self.pen_log)
        status, reason, code = "done", "", ""
        try:
            for st in job["strokes"]:
                log = StrokeLog(line_id, st["index"], st["from_m"], st["to_m"],
                                tuple(st["draw"]["pen_start"]), tuple(st["draw"]["pen_end"]))
                logs.append(log)
                self._run_stroke(st, log)
        except Abort as ab:
            self._halt()
            status, reason, code = "aborted", ab.reason, ab.code
        except Exception as exc:   # never leave the pen down or the wheels turning
            self._halt()
            status, reason, code = "aborted", f"internal error: {exc!r}", "internal"
        self.live = None
        intervals = self.drawn_intervals(line_id, logs)
        if status == "done":
            self.done.add(line_id)
            self.partial.pop(line_id, None)
        else:
            self.partial[line_id] = intervals
        lat = [abs(float(v)) for lg in logs for v in lg.lateral]
        pen_downs = [t for t, c in self.pen_log[n_pen0:] if c == PEN_DOWN]
        gaps = [b - a for a, b in zip(pen_downs, pen_downs[1:])]
        last = logs[-1] if logs else None
        return {
            **base, "status": status, "reason": reason, "abort_code": code,
            "drawn_m": round(float(sum(lg.drawn_m for lg in logs)), 4),
            "drawn_intervals": intervals,
            "progress_m": round(last.from_m + math.copysign(last.drawn_m, last.to_m - last.from_m), 4) if last else 0.0,
            "max_lateral_error_mm": round(max(lat) * 1000, 2) if lat else None,
            "rms_lateral_error_mm": round(math.sqrt(sum(v * v for v in lat) / len(lat)) * 1000, 2) if lat else None,
            "end_error_mm": ({"along": last.end_along_mm, "lateral": last.end_lateral_mm}
                             if last and last.end_along_mm is not None else None),
            "pen_down_sends": len(pen_downs),
            "max_pen_down_gap_s": round(max(gaps), 3) if gaps else None,
            "max_localization_silence_s": round(self.max_silence, 3),
            "duration_s": round(self.io.now() - t_start, 2),
            "strokes": [{"index": lg.index, "from_m": lg.from_m, "to_m": lg.to_m,
                         "drawn_m": round(float(lg.drawn_m), 4), "status": lg.status,
                         "end_along_mm": lg.end_along_mm, "end_lateral_mm": lg.end_lateral_mm}
                        for lg in logs],
            "note": "errors are from the localization estimate, not ground truth",
        }

    def _run_stroke(self, st: dict, log: StrokeLog) -> None:
        a, b = tuple(st["draw"]["pen_start"]), tuple(st["draw"]["pen_end"])
        L = st["draw"]["length_m"]
        heading = math.radians(st["heading_deg"])
        log.status = "transit"
        self.transit([tuple(p) for p in st["transit"]["path"]])
        self._pen(PEN_UP)                      # pen up before every turn
        self.turn_to(heading)
        log.status = "approach"
        # approach on the line's own axis until the pen tip is at the start point
        self.drive_axis(a, b, self.pen_offset, 0.0, self.p.v_approach, self.f.stop_tol_m)
        log.status = "pen_down"
        self._pen(PEN_DOWN)
        if not self.wait_pen(PEN_STATE_DOWN, resend=PEN_DOWN):
            raise Abort(f"pen did not report DOWN within {self.p.pen_wait_s:.1f} s "
                        f"(state {self.io.pen_state()})", "pen_timeout")
        log.status = "drawing"
        self.drive_axis(a, b, self.pen_offset, L, self.p.v_draw, self.f.stop_tol_m, drawing=True, log=log)
        e = axis_errors(self._pose(), a, b, self.pen_offset, L)
        log.end_along_mm = round(float(-e.remaining) * 1000, 2)
        log.end_lateral_mm = round(float(e.lateral) * 1000, 2)
        log.drawn_m = float(max(log.drawn_m, min(L, e.s)))
        log.status = "pen_up"
        self._pen(PEN_UP)
        if not self.wait_pen(PEN_STATE_UP, resend=PEN_UP):
            raise Abort("pen did not report UP after the line", "pen_timeout")
        back = st["exit"]["back_off_m"]
        if back > 0.0:
            pose = self._pose()
            c, s = math.cos(heading), math.sin(heading)
            # straight reverse along the axis (pen up), stopped on the pose
            self._back_off((pose[0], pose[1]), (-c, -s), back)
        log.status = "done"

    def _back_off(self, start: Point, direction: Point, dist: float) -> None:
        t0 = self.io.now()
        self.io.publish_path([start, (start[0] + dist * direction[0], start[1] + dist * direction[1])])
        while True:
            self._checks(moving=True)
            pose = self._pose()
            moved = (pose[0] - start[0]) * direction[0] + (pose[1] - start[1]) * direction[1]
            if moved >= dist - 0.005:
                break
            self.io.cmd(-0.04, 0.0)
            if self.io.now() - t0 > dist / 0.04 * 3 + 5:
                raise Abort("back-off took too long", "timeout")
            self._tick()
        self.io.cmd(0.0, 0.0)

    def stop(self) -> None:
        self._halt()
        self.io.publish_path([])
