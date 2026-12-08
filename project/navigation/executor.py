"""Motion executor: runs one planned line in closed loop on the map pose (NV-1 to NV-5, PL-2).

Claude-written (2026-11-20). No ROS: it talks to the robot through a RobotIO
object (ros_io.RosRobotIO on the car or in Gazebo, sim2d.SimIO in the tests), so
the same code runs everywhere.

execute_line(line_id) plans the line from the robot's CURRENT pose (so a transit
after an abort or a detour starts where the robot really is), then for each stroke:
  pen up -> transit legs (turn in place, drive) -> turn to the line heading ->
  approach on the line axis until the pen tip is at the start point, stop ->
  start check: hold still until consecutive lidar fixes agree; if the pen tip is
  then too far off the line, back off and approach once more ->
  pen down, wait until the stage reports DOWN -> draw, pen-down resent every
  0.5 s -> stop when the pen tip's remaining distance (absolute pose) is ~0 ->
  pen up -> back off along the axis if the plan needs room to turn.
Abort (wheels stopped and pen up in the same tick, reason and progress reported):
  * a stop request (safety detector, agent, operator) - SF-2, SF-3;
  * no accepted localization update for more than 1.5 s while moving - LC-4;
  * the pen tip more than 15 mm off the line while drawing - NV-5, or more than
    10 mm off at the start after the extra approach;
  * the pen stage in fault, the pen not going down, the robot leaving the bounds,
    or a phase taking far longer than planned.
Refuse to start (LC-5): localization not healthy, or its position sigma above the
accuracy budget (AC-2: 2 sigma within 20 mm -> sigma 10 mm).

Dry run (Claude-written, 2026-11-26): with PEN_DRY_RUN=1 in the environment (or
ExecParams.dry_run) every move is the same, but pen-down is never sent, the wait
for the stage to report DOWN is skipped, and the ink check is off (there is no
ink). The pen tip still follows each line and its lateral error is still checked.
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field
from typing import Protocol

from .follower import AxisErrors, FollowerParams, axis_errors, follow_cmd, speed_cmd, turn_cmd
from .geometry import Point, Pose, body_point
from .planner import Planner

PEN_UP, PEN_DOWN, PEN_HOME = 0, 1, 2
# Firmware pen_stage.h (2026-11-30): 200 + n sets the pen-down depth to n motor steps below
# the top stop, for the pen-downs that follow. Never more than PEN_DEPTH_MAX: the stage's
# lower stop is at 66-68 steps and pushing against it lost steps (camera sweep, 2026-11-30).
PEN_DEPTH_BASE = 200
PEN_DEPTH_MAX = 66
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
    def publish_path(self, points: list[Point], heading: float | None = None) -> str | None: ...   # /job/path (base_link, map
    #       frame); returns a token for route_checked(token), which an io may leave out


@dataclass
class ExecParams:
    rate_hz: float = 20.0
    v_draw: float = 0.05             # NV-4
    v_transit: float = 0.15          # NV-4
    v_approach: float = 0.05
    pen_resend_s: float = 0.5        # PL-2: at least once a second (firmware lifts after 2 s)
    max_lateral_m: float = 0.015     # NV-5
    loc_silent_s: float = 1.5        # LC-4 (1.0 s before 2026-11-27: real-car Wi-Fi gaps and turn-in-place
                                     # rejections ran 1.01-1.10 s and stopped 11 of 12 tries in dryrun9)
    max_sigma_xy_m: float = 0.010    # LC-5
    pen_wait_s: float = 2.5          # time allowed for the stage to report DOWN / UP
    leg_tol_m: float = 0.003         # transit leg end tolerance: the last leg ends on the line
                                     # axis, so its error becomes the approach's lateral error
    bounds_slack_m: float = 0.05     # abort if base_link leaves the bounds by more
    timeout_factor: float = 3.0      # a phase may take this much longer than planned (+10 s)
    settle_s: float = 0.3
    # Start check (Claude, 2026-11-27, dry run 13): at the end of an approach a burst of
    # late scans swung the heading 88 -> 94 deg and the first drawing tick saw the pen tip
    # 15.8 mm off the line (NV-5 abort at 0.00 m). Before the pen goes down the robot now
    # stands still until start_fixes consecutive accepted fixes agree, then needs the pen
    # tip within start_lateral_max_m of the line, else backs off and approaches once more.
    start_fixes: int = 3
    start_spread_m: float = 0.003        # pen-tip lateral spread over those fixes
    start_spread_deg: float = 1.0        # heading spread over those fixes
    start_wait_s: float = 4.0            # then go on with the latest pose
    start_lateral_max_m: float = 0.010   # 2/3 of NV-5's 15 mm, room for the follower
    start_reapproaches: int = 1
    start_backoff_m: float = 0.10        # inside the 0.15 m approach the planner reserves
    # Before a move the detector must have checked its route (2026-11-28, take edge1b):
    route_wait_s: float = 2.0      # for the detector's answer (3 scans)
    route_clear_s: float = 4.0     # then for a stop that belonged to the old route to run out
    #                                (a person's 3 s, SF-3); a stop on the new route outlasts it
    dry_run: bool = field(default_factory=lambda: os.environ.get("PEN_DRY_RUN", "") in ("1", "true", "yes"))
    # Roll-on (Claude, 2026-11-30): after pen-up the car drives straight on this far with the pen
    # up, then back to the line end, so the downward camera (0.135 m behind the pen) passes over
    # the end of the stroke. Only when a line check is running (io.line_camera_active()), never
    # in a dry run, and only as far as the body stays on the sheet and clear of the boxes.
    # ROLL_ON_M in the environment changes it; 0 switches it off.
    roll_on_m: float = field(default_factory=lambda: float(os.environ.get("ROLL_ON_M", "0.14")))
    roll_on_min_m: float = 0.03          # less room than this: no roll-on
    after_stop_wait_s: float = 4.0       # a data gap during the roll-on: wait this long for it to clear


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
    roll_on_m: float = 0.0
    after_line_stop: str = ""           # why the roll-on or the return from it was cut short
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
        # Pen-down depth sent before each pen-down (PEN_DEPTH_BASE + n); None = the firmware's
        # own pen-down. PEN_DEPTH_STEPS in the environment sets it for a session without the
        # agent's line tuner; the tuner sets it line by line (set_draw_settings).
        self.pen_depth_steps: int | None = None
        env_depth = os.environ.get("PEN_DEPTH_STEPS", "")
        if env_depth.isdigit() and int(env_depth) > 0:
            self.pen_depth_steps = min(PEN_DEPTH_MAX, int(env_depth))
        self.max_silence = 0.0
        self.start_checks: list[dict] = []              # one per start check, newest last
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
    def set_draw_settings(self, v_draw: float | None = None, lookahead_m: float | None = None,
                          pen_depth_steps: int | None = None) -> dict:
        """Settings for the strokes that follow (Claude, 2026-11-30: the agent's line tuner
        changes them between lines). Each value is clamped to a range that is safe on the
        car; a value left out stays as it is. Returns what is now in force."""
        if v_draw is not None:
            self.p.v_draw = min(0.08, max(0.02, float(v_draw)))
        if lookahead_m is not None:
            self.f.lookahead_m = min(0.15, max(0.04, float(lookahead_m)))
        if pen_depth_steps is not None:
            self.pen_depth_steps = min(PEN_DEPTH_MAX, max(1, int(pen_depth_steps)))
        return {"v_draw": self.p.v_draw, "lookahead_m": self.f.lookahead_m,
                "pen_depth_steps": self.pen_depth_steps}

    def _pen(self, cmd: int) -> None:
        if self.p.dry_run and cmd == PEN_DOWN:
            return                      # dry run: the pen never goes down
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
        if drawing_errs is not None and not self.p.dry_run and self.io.line_missing():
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
        self.io.publish_path([(p0[0], p0[1])], target)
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
        first = True
        for b in path[1:]:
            pose = self._pose()
            if math.dist(pose[:2], b) <= self.p.leg_tol_m:
                continue
            target = math.atan2(b[1] - pose[1], b[0] - pose[0])
            if first:
                # The planner checks turning room at the points it plans from. The car may stand
                # somewhere else (a roll-on cut short, a move by hand): never turn the body into
                # a box (Claude, 2026-11-30).
                ok, why = self.planner.turn_clear((pose[0], pose[1]), pose[2], target,
                                                  self.planner.p.draw_margin_m)
                if not ok:
                    raise Abort(f"no room to turn here: {why}. Move the robot clear by hand", "no_turn_room")
                first = False
            self.turn_to(target)
            pose = self._pose()
            a = (pose[0], pose[1])
            self.drive_axis(a, b, (0.0, 0.0), math.dist(a, b), self.p.v_transit, self.p.leg_tol_m)

    # ----- the route check before a move ---------------------------------------
    def announce(self, points: list[Point]) -> str | None:
        """Publish the route about to be driven and wait until the detector has checked that
        route; no motion. Returns why it must not be driven, or None (preflight still decides).

        Without this the detector judged the car by where it happened to point after the last
        stop, and the stop it raised kept the car from turning away (take edge1b)."""
        token = self.io.publish_path(points)
        checked = getattr(self.io, "route_checked", None)
        if checked is None or token is None:
            return None                         # no detector behind this io (2D simulator)
        t0 = self.io.now()
        while True:
            answer = checked(token)
            if answer:
                break
            if getattr(self.io, "agent_stop", None):
                return None                     # preflight refuses with that reason
            if self.io.now() - t0 > self.p.route_wait_s:
                if answer is None:
                    return None                 # an older detector: preflight, as before
                return "the object detector has not checked the route (no scans?)"
            self._tick()
        # The answer and /safety/stop are separate topics: let the stop arrive.
        self.io.sleep(0.15)
        t0 = self.io.now()
        while self.io.stop_requested() and self.io.now() - t0 < self.p.route_clear_s:
            if getattr(self.io, "agent_stop", None):
                break
            self._tick()
        return None

    def _job_for(self, line_id: str) -> tuple[dict | None, str, list[Point]]:
        """The plan for one line from here: (job, why not, route of its first stroke)."""
        pose = self.io.pose()
        plan = self.planner.plan(start=pose, done=sorted(self.done), partial=self.partial, only=[line_id])
        if not plan["jobs"]:
            why = next((u["reason"] for u in plan["unplannable"] if u["line_id"] == line_id),
                       "nothing left to draw")
            return None, why, []
        st = plan["jobs"][0]["strokes"][0]
        path = [tuple(p) for p in st["transit"]["path"]]
        h = math.radians(st["heading_deg"])
        a, L = tuple(st["draw"]["pen_start"]), st["draw"]["length_m"]
        end = body_point((a[0] + L * math.cos(h), a[1] + L * math.sin(h), h),
                         -self.pen_offset[0], -self.pen_offset[1])
        return plan["jobs"][0], "", [(pose[0], pose[1])] + path[1:] + [end]

    def preview_line(self, line_id: str) -> str | None:
        """Have the detector check the line's route now, so that what it reports is about this
        line. No motion, and no permission: execute_line checks again."""
        if self.io.pose() is None or self.planner.m.line(line_id) is None:
            return None
        _, _, route = self._job_for(line_id)
        return self.announce(route) if route else None

    def preview_goal(self, goal: Point) -> str | None:
        pose = self.io.pose()
        found = None if pose is None else self.planner.transit((pose[0], pose[1]), goal)
        return self.announce(list(found[0])) if found and len(found[0]) > 1 else None

    # ----- public API ----------------------------------------------------------
    def preflight(self, stop: bool = True) -> str | None:
        why = self.io.stop_requested() if stop else None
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
        # everything but the stop, then the route to the detector, then everything
        why = self.preflight(stop=False)
        if why:
            self._halt()
            return {**base, "reason": why}
        job, reason, route = self._job_for(line_id)
        if job is None:
            return {**base, "reason": f"not plannable: {reason}"}
        why = self.announce(route) or self.preflight()
        if why:
            self._halt()
            return {**base, "reason": why}
        logs: list[StrokeLog] = []
        self.live = (line_id, logs)
        self.max_silence = 0.0
        n_pen0 = len(self.pen_log)
        n_start0 = len(self.start_checks)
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
            "roll_on_m": round(max((lg.roll_on_m for lg in logs), default=0.0), 3),
            "after_line_stop": "; ".join(lg.after_line_stop for lg in logs if lg.after_line_stop),
            "start_checks": self.start_checks[n_start0:],
            "duration_s": round(self.io.now() - t_start, 2),
            "strokes": [{"index": lg.index, "from_m": lg.from_m, "to_m": lg.to_m,
                         "drawn_m": round(float(lg.drawn_m), 4), "status": lg.status,
                         "end_along_mm": lg.end_along_mm, "end_lateral_mm": lg.end_lateral_mm}
                        for lg in logs],
            "note": "errors are from the localization estimate, not ground truth",
            "dry_run": self.p.dry_run,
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
        self._start_check(a, b, heading, log)
        log.status = "pen_down"
        if self.pen_depth_steps and not self.p.dry_run:
            self.io.pen(PEN_DEPTH_BASE + self.pen_depth_steps)     # for the pen-down that follows
        self._pen(PEN_DOWN)
        if not self.p.dry_run and not self.wait_pen(PEN_STATE_DOWN, resend=PEN_DOWN):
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
        log.status = "after_ink"
        self._after_ink(st, log, a, b, heading, L)
        log.status = "done"

    # A stop for missing data (a Wi-Fi gap) clears by itself; one for an object does not.
    DATA_GAP_WORDS = ("no lidar scans", "no fresh map pose", "silent")

    def _after_ink(self, st: dict, log: StrokeLog, a: Point, b: Point, heading: float, L: float) -> None:
        """The roll-on for the camera, then back to the planned exit point (the line end, or
        behind it by the planner's back-off). The stroke's ink is complete when this starts, so
        a stop in here does not fail the line (it used to leave a finished line 'aborted' with
        nothing left to draw): the car halts and the reason goes into the result. After a data
        gap it waits for the stop to clear and still makes the return move, because the next
        move was planned from the exit point. After anything else it stays where it is; the
        next transit refuses to turn there if there is no room (transit())."""
        c, s = math.cos(heading), math.sin(heading)
        try:
            log.roll_on_m = self._roll_on(a, b, heading, L)
        except Abort as ab:
            self._halt()
            log.after_line_stop = ab.reason
            gap = ab.code == "localization_silent" or any(w in ab.reason for w in self.DATA_GAP_WORDS)
            if not (gap and self._wait_clear(self.p.after_stop_wait_s)):
                return
        try:
            pose = self._pose()
            over = max(0.0, axis_errors(pose, a, b, self.pen_offset, L).s - L)   # pen past the line end
            log.roll_on_m = max(log.roll_on_m, over)
            back = st["exit"]["back_off_m"] + over
            if back > 0.005:
                # straight reverse along the axis (pen up), stopped on the pose
                self._back_off((pose[0], pose[1]), (-c, -s), back)
        except Abort as ab:
            self._halt()
            log.after_line_stop = f"{log.after_line_stop}; {ab.reason}" if log.after_line_stop else ab.reason

    def _wait_clear(self, seconds: float) -> bool:
        """Stand still until nothing asks for a stop any more; False if it lasts longer."""
        t0 = self.io.now()
        while self.io.now() - t0 < seconds:
            self.io.cmd(0.0, 0.0)
            try:
                self._checks(moving=False)
                return True
            except Abort:
                self._tick()
        return False

    def roll_on_room(self, base: Point, heading: float) -> float:
        """How far the car can drive straight on from `base` with the whole body on the sheet
        and clear of the mapped boxes: roll_on_m, or less in 1 cm steps, or 0."""
        c, s = math.cos(heading), math.sin(heading)
        d = self.p.roll_on_m
        while d >= self.p.roll_on_min_m - 1e-9:
            end = (base[0] + d * c, base[1] + d * s)
            on_sheet = all(self.planner.m.in_bounds(p, 0.0) for p in self.planner.footprint_at(end, heading))
            if on_sheet and self.planner.sweep_clear(base, end, heading, self.planner.p.draw_margin_m)[0]:
                return d
            d -= 0.01
        return 0.0

    def _roll_on(self, a: Point, b: Point, heading: float, L: float) -> float:
        """Pen up, straight on along the line's axis at the drawing speed. Returns the distance."""
        active = getattr(self.io, "line_camera_active", None)
        if self.p.dry_run or self.p.roll_on_m <= 0.0 or active is None or not active():
            return 0.0
        pose = self._pose()
        room = self.roll_on_room((pose[0], pose[1]), heading)
        if room <= 0.0:
            return 0.0
        s0 = axis_errors(pose, a, b, self.pen_offset, L).s
        self.drive_axis(a, b, self.pen_offset, s0 + room, self.p.v_draw, self.f.stop_tol_m)
        return float(axis_errors(self._pose(), a, b, self.pen_offset, L).s - s0)

    def settle_fixes(self, a: Point, b: Point) -> tuple[AxisErrors, int, bool]:
        """Stand still until start_fixes consecutive accepted lidar fixes agree on the pen
        tip's lateral error and the heading (or start_wait_s passes). A new fix shows as
        loc_age() going down. Returns the pen-tip errors at the latest pose, the number of
        fixes seen, and whether they agreed."""
        t0 = self.io.now()
        last_age = self.io.loc_age()
        fixes: list[tuple[float, float]] = []
        seen = 0
        while True:
            self.io.cmd(0.0, 0.0)
            self._checks(moving=False)
            age = self.io.loc_age()
            if age < last_age:
                e = axis_errors(self._pose(), a, b, self.pen_offset, 0.0)
                fixes = (fixes + [(e.lateral, e.heading)])[-self.p.start_fixes:]
                seen += 1
                if len(fixes) == self.p.start_fixes:
                    lats = [f[0] for f in fixes]
                    hds = [f[1] for f in fixes]
                    if (max(lats) - min(lats) <= self.p.start_spread_m
                            and math.degrees(max(hds) - min(hds)) <= self.p.start_spread_deg):
                        return e, seen, True
            last_age = age
            if self.io.now() - t0 > self.p.start_wait_s:
                return axis_errors(self._pose(), a, b, self.pen_offset, 0.0), seen, False
            self._tick()

    def _start_check(self, a: Point, b: Point, heading: float, log: StrokeLog) -> None:
        """Before the pen goes down: a settled pose with the pen tip close enough to the line."""
        log.status = "start_check"
        for attempt in range(self.p.start_reapproaches + 1):
            e, seen, agreed = self.settle_fixes(a, b)
            rec = {"line_id": log.line_id, "stroke": log.index, "attempt": attempt, "fixes": seen,
                   "agreed": agreed, "lateral_mm": round(float(e.lateral) * 1000, 2),
                   "heading_err_deg": round(math.degrees(float(e.heading)), 2)}
            self.start_checks.append(rec)
            if abs(e.lateral) <= self.p.start_lateral_max_m:
                return
            if attempt == self.p.start_reapproaches:
                break
            # back off along the axis (pen up) and approach again: the follower takes the
            # lateral error out over the approach
            pose = self._pose()
            self._back_off((pose[0], pose[1]), (-math.cos(heading), -math.sin(heading)),
                           self.p.start_backoff_m)
            self.turn_to(heading)
            log.status = "approach"
            self.drive_axis(a, b, self.pen_offset, 0.0, self.p.v_approach, self.f.stop_tol_m)
            log.status = "start_check"
        raise Abort(f"pen tip {abs(e.lateral) * 1000:.1f} mm off the line at the start after "
                    f"{self.p.start_reapproaches + 1} approaches (limit "
                    f"{self.p.start_lateral_max_m * 1000:.0f} mm)", "start_offset")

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

    def go_to(self, goal: Point, heading: float | None = None) -> dict:
        """Pen-up move of base_link to `goal` on the planner's transit path (20 cm from
        obstacles), then optionally turn in place to `heading`. Same aborts as a line.
        Claude-written, 2026-11-26 (the agent's go_to_point had no backend)."""
        t0 = self.io.now()
        base = {"status": "refused", "reason": "", "goal": [round(goal[0], 4), round(goal[1], 4)]}
        why = self.preflight(stop=False)
        if why:
            self._halt()
            return {**base, "reason": why}
        pose = self.io.pose()
        if math.dist(pose[:2], goal) < 0.01:
            path = [(pose[0], pose[1])]          # already there: only the final turn
        else:
            start, lead = (pose[0], pose[1]), []
            if not self.planner.in_bounds(start):
                # just past the sheet's edge (the executor allows bounds_slack_m): first a
                # straight leg to the nearest point 2 cm inside, then plan from there
                (x0, y0), (x1, y1) = self.planner.m.bounds
                inside = (min(max(start[0], x0 + 0.02), x1 - 0.02), min(max(start[1], y0 + 0.02), y1 - 0.02))
                if self.planner.seg_clearance(start, inside) < self.planner.req:
                    return {**base, "reason": "outside the drawing and no clear way back inside"}
                start, lead = inside, [(pose[0], pose[1])]
            found = self.planner.transit(start, goal)
            if found is None:
                return {**base, "reason": "no collision-free path to the goal"}
            path = lead + found[0]
        if heading is not None:
            ok, why = self.planner.turn_clear(goal, math.atan2(goal[1] - path[-2][1], goal[0] - path[-2][0])
                                              if len(path) > 1 else pose[2], heading,
                                              self.planner.p.draw_margin_m)
            if not ok:
                return {**base, "reason": f"cannot turn to the final heading at the goal: {why}"}
        why = self.announce([(pose[0], pose[1])] + list(path[1:])) or self.preflight()
        if why:
            self._halt()
            return {**base, "reason": why}
        status, reason, code = "done", "", ""
        try:
            self.transit(path)
            if heading is not None:
                self.turn_to(heading)
        except Abort as ab:
            self._halt()
            status, reason, code = "aborted", ab.reason, ab.code
        except Exception as exc:   # never leave the wheels turning
            self._halt()
            status, reason, code = "aborted", f"internal error: {exc!r}", "internal"
        self.io.cmd(0.0, 0.0)
        end = self.io.pose()
        return {**base, "status": status, "reason": reason, "abort_code": code,
                "path": [[round(p[0], 4), round(p[1], 4)] for p in path],
                "end_pose": None if end is None else [round(end[0], 4), round(end[1], 4),
                                                      round(math.degrees(end[2]), 2)],
                "end_error_mm": None if end is None else round(math.dist(end[:2], goal) * 1000, 1),
                "duration_s": round(self.io.now() - t0, 2)}

    def stop(self) -> None:
        self._halt()        # the path stays: while stopped, the detector keeps judging the route
