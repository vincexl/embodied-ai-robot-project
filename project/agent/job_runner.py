"""The operator flow in code: plan the job, ask per line, draw, handle objects.

Claude-written (2026-11-20). Everything that decides whether the robot may move
lives here, not in the language model (decision D4, AG-3):

  plan first (PL-1)     make_plan() plans every remaining line and prints the summary
                        before the first question.
  ask per line (AG-3)   "Draw L2 (0.80 m, from (x, y) to (x, y))? [y/n/skip/abort]".
                        The answer is written to the job log; only a "y" records
                        Approved, and execute_line() refuses a line that is not
                        Approved for the current plan's sha256.
  gates (AG-6, SF-5,    execute_line() refuses unknown lines, unapproved lines, lines
  SF-7)                 or plan points outside the drawing, battery < 11.0 V, a drive
                        status older than 3 s, unhealthy localization, a silent
                        object detector.
  objects (SF-2, SF-3,  while a line runs, a report on /objects/unexpected stops the
  PL-6)                 robot (the executor stops too) and the code asks
                        "[w]ait and recheck / [p]lan around it / [s]kip this line /
                        [a]bort job". A moving object (a person) is waited out until
                        the path is clear for 3 s, and the operator is still asked.
                        Plan-around re-plans with the object as an obstacle and shows
                        what changed before the next permission question.
  job state (AG-7)      every change is published on /job/state for the web page.

The LLM reaches this code only through the tools in car_tools.py.
"""
from __future__ import annotations

import hashlib
import inspect
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field
from typing import Callable

from job_log import JobLog, TransitionError
from mission import (Mission, pen_tip_position, point_in_polygon, point_segment_distance,
                     project_on_polyline, square_polygon)


# An object reported within this distance of an obstacle the operator confirmed with
# "plan around" is that obstacle seen again, not a new one.
CONFIRMED_MATCH_M = 0.10


def _env_float(name: str, default: float) -> float:
    return float(os.environ.get(name, default))


@dataclass
class Settings:
    low_battery_mv: int = int(os.environ.get("CAR_LOW_BATTERY_MV", "11000"))
    status_max_age_s: float = 3.0           # the Pico publishes status at least once a second
    loc_max_age_s: float = 1.5              # LC-4: no silent stretch over 1.5 s
    loc_max_std_m: float = _env_float("LOC_MAX_STD_M", 0.05)
    objects_max_age_s: float = 2.0          # the detector publishes every scan (10 Hz)
    require_detector: bool = os.environ.get("REQUIRE_OBJECT_DETECTOR", "1") != "0"
    person_clear_s: float = 3.0             # SF-3
    classify_s: float = 1.2                 # after a stop, watch this long for a moving object
                                            # (W4 judges motion over 1 s of scans)
    person_timeout_s: float = 120.0
    wait_recheck_s: float = 10.0
    poll_s: float = 0.05
    progress_log_s: float = 0.25            # drawn intervals of a Running line go to the log this often
                                            # (1 s left 4.6 cm drawn twice after a kill in live S6)
    stop_join_s: float = 5.0                # how long the executor may take to return after stop()
    summary_wait_s: float = 1.0             # W4 publishes /line_check/summary at pen-up
    summary_wait_camera_s: float = 6.0      # with a line check running: the summary comes after
    #                                         the roll-on, or 4 s after pen-up when there was no
    #                                         room to roll on (line_monitor.tail_stall_s)
    zone_radius_m: float = _env_float("WORK_ZONE_RADIUS_M", 0.5)
    arrive_radius_m: float = _env_float("ARRIVE_RADIUS_M", 0.05)
    # Resume after a restart from where the pen tip is (AG-5, PL-5; W8):
    resume_pose_wait_s: float = 5.0         # wait this long for the first pose after start-up
    resume_tip_lateral_m: float = 0.03      # the tip must be this close to the line
    resume_tip_reach_m: float = 0.10        # and at most this far past the logged interval
    # Drive back to the dock with the pen up when a job finishes (Claude, 2026-11-28):
    return_to_dock: bool = os.environ.get("RETURN_TO_DOCK", "1") != "0"


def plan_sha256(plan: dict) -> str:
    return hashlib.sha256(json.dumps(plan, sort_keys=True, default=str).encode()).hexdigest()


def fmt_xy(p) -> str:
    return f"({p[0]:.2f}, {p[1]:.2f})"


def fmt_duration(seconds: float) -> str:
    m, s = divmod(int(round(seconds)), 60)
    return f"{m} min {s:02d} s" if m else f"{s} s"


def camera_summary(checks: list[dict]) -> dict:
    """Condense the /line_check messages seen while the pen was down during one line (VS-5,
    W4's detector). A frame tagged with a pen_state other than 1 (down) is left out: with the
    pen up (transit, approach, the turn after pen-up) the camera sees other ink, and those
    frames made L2-L4 read 27 mm / 5 deg in the live trace while the pen-down frames and W4's
    own per-line summary read under 1.2 mm (W8, 2026-11-21). Untagged frames are kept."""
    checks = [c for c in checks if c.get("pen_state", 1) == 1]
    if not checks:
        return {"frames": 0, "note": "no /line_check messages with the pen down during the line"}
    present = [c for c in checks if c.get("present")]
    offsets = [abs(float(c.get("offset_mm", 0.0))) for c in present]
    angles = [float(c.get("angle_deg", 0.0)) for c in present]
    return {"frames": len(checks), "present_fraction": round(len(present) / len(checks), 3),
            "mean_abs_offset_mm": round(sum(offsets) / len(offsets), 2) if offsets else None,
            "max_abs_offset_mm": round(max(offsets), 2) if offsets else None,
            "mean_angle_deg": round(sum(angles) / len(angles), 2) if angles else None}


class JobInterrupted(Exception):
    """Ctrl+C arrived: the job ends, and an answer typed after it counts for nothing."""


class JobRunner:
    def __init__(self, mission: Mission, log: JobLog, io, nav,
                 ask: Callable[[str], str] | None = None, say: Callable[[str], None] = print,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep, settings: Settings | None = None,
                 tuner=None):
        self.mission, self.log, self.io, self.nav = mission, log, io, nav
        self.tuner = tuner          # line_tuner.LineTuner, or None: drawing settings stay fixed
        self.ask = ask or input
        self.say = say
        self.clock, self.sleep = clock, sleep
        self.s = settings or Settings()
        self.plan: dict | None = None
        self.plan_sha: str | None = None
        self.current_line: str | None = None
        self.extra_obstacles: list[dict] = []
        self.last_object_event: dict | None = None
        self.job_state = "idle"     # idle, planned, waiting_for_operator, running, stopped, finished, aborted
        self._lock = threading.Lock()           # one line or drive at a time
        self._job_lock = threading.Lock()       # one job at a time, its questions included
        self.interrupted: str | None = None     # set by Ctrl+C until the next operator request

    # ── Ctrl+C ───────────────────────────────────────────────────────────
    def interrupt(self, reason: str) -> dict:
        """Stop now and refuse all motion until the operator's next request. Called from
        interrupts.py's thread. The flag comes first: a line or drive that clears the stop
        latch in the same instant is stopped again by the loop that watches it."""
        self.interrupted = reason
        return self.stop(reason)

    def begin_request(self) -> str | None:
        """A new operator request ends the interrupt. Not while an interrupted job is still
        winding down on its own thread: it must not come back to life. Returns why not."""
        if not self.interrupted:
            return None
        if not self._job_lock.acquire(blocking=False):
            return "the interrupted job is still closing; try again in a moment"
        try:
            if not self._lock.acquire(blocking=False):
                return "the car is still stopping; try again in a moment"
            self._lock.release()
            self._revoke_approvals()
            self.interrupted = None
        finally:
            self._job_lock.release()
        return None

    def _raise_if_interrupted(self) -> None:
        if self.interrupted:
            raise JobInterrupted(self.interrupted)

    def _revoke_approvals(self) -> None:
        """A yes given before Ctrl+C is spent: the line is asked about again."""
        for lid in self.log.ids_in("Approved"):
            self._set_state_quiet(lid, "Planned", note="approval dropped by an interrupt")

    # ── safety gates ─────────────────────────────────────────────────────
    def localization_refusal(self) -> str | None:
        pose = self.io.pose()
        if pose is None:
            return "no localization: nothing received on /odometry/global"
        if pose["age_s"] > self.s.loc_max_age_s:
            return f"localization is stale: last /odometry/global {pose['age_s']:.1f} s ago"
        if pose.get("std_m", 0.0) > self.s.loc_max_std_m:
            return (f"localization uncertainty {pose['std_m'] * 100:.1f} cm is above the "
                    f"{self.s.loc_max_std_m * 100:.1f} cm limit")
        if not self.mission.inside(pose["x"], pose["y"]):
            return f"robot at {fmt_xy((pose['x'], pose['y']))} is outside the drawing ({self.mission.bounds_text()})"
        return None

    def motion_refusal(self) -> str | None:
        """Why the robot must not move now, or None. Checked before every line."""
        if self.interrupted:
            return f"stopped by {self.interrupted}; waiting for the operator's next request"
        st = self.io.status()
        if st is None or st["age_s"] > self.s.status_max_age_s:
            return (f"no /pico/drive/status in the last {self.s.status_max_age_s:.0f} s; "
                    "is the Pico (or the simulation) running?")
        if st["battery_mv"] < self.s.low_battery_mv:
            return (f"battery {st['battery_mv'] / 1000:.2f} V is below "
                    f"{self.s.low_battery_mv / 1000:.2f} V; charge it before driving")
        if st.get("pen_state") == 5:
            return "the pen stage reports a fault"
        if st.get("pen_state") == 4:
            return "the pen stage is not homed; home it first (/pico/pen/cmd 2)"
        loc = self.localization_refusal()
        if loc:
            return loc
        if self.s.require_detector:
            _, age = self.io.objects()
            if age is None or age > self.s.objects_max_age_s:
                return "the object detector is silent (no /objects/unexpected); it must run before any motion"
        return None

    def safety_refusal(self) -> str | None:
        """The detector's stop, for the status report. Not a motion gate: a job has its own
        route checked before it moves, and the executor enforces the stop."""
        status, age = self.io.safety_status()
        if status is None:
            return None                         # motion_refusal covers a missing detector
        if age > 1.5:
            return "the object detector is silent (/safety/status)"
        if not status.get("stop"):
            return None
        where = {"straight ahead": "; no route is set, so it checks straight ahead of the car and a "
                                   "job will check its own route first"}.get(status.get("checking"), "")
        return f"safety stop: {status.get('reason') or 'no reason given'}{where}"

    def objects_present(self) -> list[dict]:
        """Fresh unexpected objects, minus the ones the operator already confirmed as
        obstacles with "plan around" (they are in the plan now, PL-6)."""
        objs, age = self.io.objects()
        if age is None or age > self.s.objects_max_age_s:
            return []
        return [o for o in objs if not self._is_confirmed_obstacle(o)]

    def _is_confirmed_obstacle(self, obj: dict) -> bool:
        p = (float(obj.get("x", 0.0)), float(obj.get("y", 0.0)))
        for obs in self.extra_obstacles:
            poly = obs["polygon"]
            if point_in_polygon(p, poly) or min(
                    point_segment_distance(p, a, b) for a, b in zip(poly, poly[1:] + poly[:1])
            ) <= CONFIRMED_MATCH_M:
                return True
        return False

    def line_refusal(self, line_id: str, need_approval: bool = True) -> str | None:
        """Why this line must not be drawn now, or None (AG-6, SF-7)."""
        line = self.mission.line(line_id)
        if line is None:
            return f"unknown line {line_id!r}; the drawing has {sorted(self.mission.lines)}"
        lid = line["id"]
        outside = [p for p in line["points"] if not self.mission.inside(*p)]
        if outside:
            return f"{lid} has points outside the drawing ({self.mission.bounds_text()}): {outside}"
        state = self.log.state(lid)
        if state == "Done":
            return f"{lid} is already Done"
        if state == "Running":
            return f"{lid} is still Running from an earlier session; the operator must resolve it first"
        if self.plan is None:
            return "there is no plan yet; call plan_job first"
        bad = next((u for u in self.plan["unplannable"] if u["id"] == lid), None)
        if bad:
            return f"{lid} is not plannable: {bad['reason']}"
        if lid not in self.plan["order"]:
            return f"{lid} is not in the current plan"
        if need_approval:
            rec = self.log.latest().get(lid, {})
            if rec.get("outcome") != "Approved" or rec.get("plan_sha256") != self.plan_sha:
                return (f"{lid} is not Approved for the current plan (state {state or 'unknown'}). "
                        "Only the operator approves a line, at the permission prompt in the terminal; "
                        "use start_marking_job to ask them")
        return None

    def refused(self, tool: str, arguments: dict, reason: str, **extra) -> dict:
        """Log a refusal in the job log (W6 scores them, S7) and return the tool result."""
        self.log.record_refusal(tool, arguments, reason)
        return {"refused": reason, **extra}

    # ── planning ─────────────────────────────────────────────────────────
    def make_plan(self, line_ids: list[str] | None = None, exclude: set[str] | None = None) -> dict:
        """Plan every remaining line (or only line_ids), log it, publish it (PL-1)."""
        all_ids = list(self.mission.lines)
        not_wanted = set(exclude or ())
        if line_ids:
            not_wanted |= {i for i in all_ids if i not in line_ids}
        done = sorted(set(self.log.ids_in("Done")) | not_wanted)
        running = self.log.ids_in("Running")
        pose = self.io.pose()
        start = ({k: pose[k] for k in ("x", "y", "heading_deg")} if pose
                 else dict(self.mission.dock))
        extra = ({"drawn_intervals": self.log.drawn_intervals()}
                 if "drawn_intervals" in inspect.signature(self.nav.plan_job).parameters else {})
        plan = self.nav.plan_job(self.mission.data, sorted(set(done) | set(running)),
                                 self.log.resume_points(), self.extra_obstacles, start, **extra)
        plan = json.loads(json.dumps(plan))          # own copy, plain JSON types
        for lid in running:
            if lid not in done:
                plan["unplannable"].append({"id": lid, "reason": "still Running from an earlier "
                                            "session; resolve it first"})
        self._drop_lines_leaving_drawing(plan)
        sha = plan_sha256(plan)
        self.log.record_plan(sha, self.mission.sha256, plan["order"], plan["unplannable"],
                             self.extra_obstacles)
        for lid in plan["order"]:
            try:
                self.log.set_state(lid, "Planned", plan_sha256=sha)
            except TransitionError:
                pass                                 # Done or Running lines keep their state
        self.plan, self.plan_sha = plan, sha
        if self.job_state in ("idle", "finished", "aborted"):
            self.job_state = "planned"
        self.publish_state()
        return plan

    def _drop_lines_leaving_drawing(self, plan: dict) -> None:
        """SF-7 on the planner's output: any planned point outside the drawing removes that line."""
        keep = []
        transit_to = {t["to_line"]: t for t in plan["transits"]}
        for line in plan["lines"]:
            pts = [line.get(k) for k in ("approach", "pen_down", "pen_up") if line.get(k)]
            pts += transit_to.get(line["id"], {}).get("path", [])
            outside = [p for p in pts if not self.mission.inside(*p)]
            if outside:
                plan["unplannable"].append({"id": line["id"], "reason":
                                            f"planned path leaves the drawing at {fmt_xy(outside[0])}"})
            else:
                keep.append(line)
        plan["lines"] = keep
        plan["order"] = [i for i in plan["order"] if any(l["id"] == i for l in keep)]
        plan["transits"] = [t for t in plan["transits"] if t["to_line"] in plan["order"]]

    def plan_line(self, line_id: str) -> dict | None:
        if not self.plan:
            return None
        return next((l for l in self.plan["lines"] if l["id"] == line_id), None)

    def plan_summary(self, plan: dict | None = None) -> str:
        plan = plan or self.plan
        if plan is None:
            return "No plan yet."
        transit_to = {t["to_line"]: t for t in plan["transits"]}
        out = [f"Plan {self.plan_sha[:8] if plan is self.plan else '(new)'} for "
               f"{self.mission.name}: {len(plan['order'])} line(s) to draw, "
               f"{plan['total_draw_m']:.2f} m of ink, {plan['total_transit_m']:.2f} m of transit, "
               f"est. {fmt_duration(plan['est_time_s'])}"]
        for n, lid in enumerate(plan["order"], 1):
            ln = self.plan_line_from(plan, lid)
            t = transit_to.get(lid)
            resume = f", resume from {ln['resume_from_m']:.2f} m" if ln.get("resume_from_m") else ""
            transit = f"   transit {t['length_m']:.2f} m from {fmt_xy(t['from'])}" if t else ""
            out.append(f"  {n}. {lid}  {ln['length_m']:.2f} m  {fmt_xy(ln['start'])} -> "
                       f"{fmt_xy(ln['end'])}{resume}{transit}")
        for u in plan["unplannable"]:
            out.append(f"  not plannable: {u['id']} - {u['reason']}")
        done = self.log.ids_in("Done")
        if done:
            out.append(f"  already done: {', '.join(done)}")
        return "\n".join(out)

    @staticmethod
    def plan_line_from(plan: dict, line_id: str) -> dict:
        return next(l for l in plan["lines"] if l["id"] == line_id)

    def plan_diff(self, old: dict, new: dict) -> str:
        changes = []
        if old["order"] != new["order"]:
            changes.append(f"order {' -> '.join(old['order']) or '-'}  became  "
                           f"{' -> '.join(new['order']) or '-'}")
        old_bad = {u["id"] for u in old["unplannable"]}
        for u in new["unplannable"]:
            if u["id"] not in old_bad:
                changes.append(f"{u['id']} is no longer plannable: {u['reason']}")
        old_t = {t["to_line"]: t["length_m"] for t in old["transits"]}
        for t in new["transits"]:
            if t["to_line"] in old_t and abs(old_t[t["to_line"]] - t["length_m"]) > 0.01:
                changes.append(f"transit to {t['to_line']}: {old_t[t['to_line']]:.2f} m -> {t['length_m']:.2f} m")
        changes.append(f"est. time {fmt_duration(old['est_time_s'])} -> {fmt_duration(new['est_time_s'])}")
        return "Plan changed:\n" + "\n".join(f"  - {c}" for c in changes)

    # ── operator prompts (the only place answers come from) ──────────────
    def ask_choice(self, prompt: str, options: dict[str, str]) -> str:
        while True:
            self._raise_if_interrupted()
            answer = self.ask(prompt).strip().lower()
            self._raise_if_interrupted()        # typed into a question that was already over
            if answer in options:
                return options[answer]
            self.say(f"  Please answer one of: {', '.join(sorted(set(options)))}")

    def ask_permission(self, lid: str) -> str:
        ln = self.plan_line(lid)
        drawn = self.log.drawn_intervals().get(lid) or []
        if ln.get("resume_from_m"):
            left = ln["length_m"] - ln["resume_from_m"]
            prompt = (f"Resume {lid} from {ln['resume_from_m']:.2f} m ({left:.2f} m left, "
                      f"to {fmt_xy(ln['end'])})? [y/n/skip/abort] ")
        elif drawn and self.log.state(lid) != "Done":
            # Partly drawn but planned from the far end (W3 picks the nearer end), so there is
            # no single resume point: still a resume, not a fresh line (W7 note; W8, 2026-11-21).
            left = ln.get("draw_m") or max(ln["length_m"] - sum(abs(b - a) for a, b in drawn), 0.0)
            way = (f"from the {fmt_xy(ln['end'])} end back toward {fmt_xy(ln['start'])}"
                   if ln.get("direction") == "reverse" else
                   f"between {fmt_xy(ln['start'])} and {fmt_xy(ln['end'])}")
            prompt = (f"Resume {lid} ({left:.2f} m left of {ln['length_m']:.2f} m, {way})? "
                      "[y/n/skip/abort] ")
        else:
            prompt = (f"Draw {lid} ({ln['length_m']:.2f} m, from {fmt_xy(ln['start'])} "
                      f"to {fmt_xy(ln['end'])})? [y/n/skip/abort] ")
        self._set_job_state("waiting_for_operator")
        answer = self.ask_choice(prompt, {"y": "y", "yes": "y", "n": "n", "no": "n",
                                          "s": "skip", "skip": "skip", "a": "abort", "abort": "abort"})
        self.log.record_answer(lid, prompt.strip(), answer, self.plan_sha)
        if answer == "y":
            self.log.set_state(lid, "Approved", plan_sha256=self.plan_sha, note="operator answered y")
        elif answer == "skip":
            self.log.set_state(lid, "Skipped", plan_sha256=self.plan_sha, note="operator skipped it")
        self.publish_state()
        return answer

    def object_text(self, obj: dict) -> str:
        return (f"Unexpected object at {fmt_xy((obj.get('x', 0.0), obj.get('y', 0.0)))}, "
                f"{float(obj.get('size_m', 0.0)):.2f} m wide, "
                f"{float(obj.get('distance_m', 0.0)):.2f} m ahead.")

    def _classify(self, obj: dict) -> dict:
        """The robot is stopped. W4 flags a person only after 1 s of its track, so an object
        that has just walked into the path is first reported as not moving (live S4, W8
        2026-11-21: the operator was asked at once, without the 3 s person wait). Watch for
        classify_s and prefer a moving report."""
        if obj.get("moving"):
            return obj
        end = self.clock() + self.s.classify_s
        while self.clock() < end:
            self._raise_if_interrupted()
            moving = [o for o in self.objects_present() if o.get("moving")]
            if moving:
                return moving[0]
            self.sleep(self.s.poll_s)
        return obj

    def wait_until_clear(self, clear_for_s: float, timeout_s: float) -> bool:
        """True once no object has been reported for clear_for_s; False after timeout_s."""
        start = self.clock()
        clear_since = None
        while self.clock() - start < timeout_s:
            self._raise_if_interrupted()
            now = self.clock()
            if self.objects_present():
                clear_since = None
            else:
                clear_since = now if clear_since is None else clear_since
                if now - clear_since >= clear_for_s:
                    return True
            self.sleep(self.s.poll_s)
        return False

    def _set_job_state(self, state: str) -> None:
        if state != self.job_state:
            self.job_state = state
            self.publish_state()

    def _person_hint(self) -> str:
        """W4's estimate from /safety/status of when the path will be clear, if it has one."""
        status, _ = self.io.safety_status()
        if status and status.get("person_clear_in_s") is not None:
            return f" The detector expects it clear in {float(status['person_clear_in_s']):.1f} s."
        return ""

    def handle_object(self, lid: str, obj: dict) -> str:
        """Ask the operator about an object; returns 'wait', 'plan', 'skip' or 'abort'."""
        self.stop("unexpected object")
        self._set_job_state("stopped")
        obj = self._classify(obj)
        while True:
            moving = bool(obj.get("moving"))
            if moving:
                self.say(f"A moving object (a person?) is in the path: {self.object_text(obj)} "
                         f"Robot stopped, pen up. Waiting until the path is clear for "
                         f"{self.s.person_clear_s:.0f} s...{self._person_hint()}")
                if self.wait_until_clear(self.s.person_clear_s, self.s.person_timeout_s):
                    self.say(f"The path has been clear for {self.s.person_clear_s:.0f} s.")
                else:
                    self.say(f"Still not clear after {self.s.person_timeout_s:.0f} s.")
            self._set_job_state("waiting_for_operator")
            prompt = (f"{self.object_text(obj)} [w]ait and recheck / [p]lan around it / "
                      f"[s]kip this line / [a]bort job ")
            decision = self.ask_choice(prompt, {"w": "wait", "wait": "wait", "p": "plan",
                                                "plan": "plan", "plan_around": "plan",
                                                "plan around": "plan", "s": "skip", "skip": "skip",
                                                "a": "abort", "abort": "abort"})
            self.log.record_object(lid, obj, decision, note="moving" if moving else "")
            self.last_object_event = {"line_id": lid, "object": obj, "decision": decision,
                                      "t": time.time()}
            self.publish_state()
            if decision == "wait":
                clear_for = self.s.person_clear_s if moving else 0.0
                if self.wait_until_clear(clear_for, self.s.wait_recheck_s):
                    self.say("Rechecked: the path is clear.")
                    return "wait"
                still = self.objects_present()
                self.say(f"Rechecked: the object is still there after {self.s.wait_recheck_s:.0f} s.")
                obj = still[0] if still else obj
                continue
            if decision == "plan":
                oid = obj.get("id", f"OBJ{len(self.extra_obstacles) + 1}")
                size = max(float(obj.get("size_m", 0.2)), 0.05)
                cx, cy = self.obstacle_centre(obj, size)
                # A square of the reported extent (size_m) behind the reported visible face,
                # as x, y, size_m for W3's add_obstacles (it keeps the footprint 0.20 m away);
                # the polygon is for the stub and the log.
                self.extra_obstacles.append({
                    "id": f"unexpected:{oid}", "source": "unexpected", "x": cx, "y": cy,
                    "size_m": size, "face_x": float(obj["x"]), "face_y": float(obj["y"]),
                    "polygon": square_polygon(cx, cy, size)})
            elif decision == "skip":
                self._set_state_quiet(lid, "Skipped", note="operator skipped it after an object")
            return decision

    def obstacle_centre(self, obj: dict, size: float) -> tuple[float, float]:
        """Where to centre the plan-around square. W4 reports the centroid of the visible face
        (section 6.1) and size_m, the extent of the returns it saw. A square centred on the
        face reached size_m / 2 toward the robot beyond the real object, and with a diagonal
        view that inflation took every remaining line out of the plan (W7's note). The object
        lies behind its visible face, so the square of the reported extent is pushed back by
        half its side, away from the robot (W8, 2026-11-21). Without a pose it stays on the face."""
        fx, fy = float(obj["x"]), float(obj["y"])
        pose = self.io.pose()
        if pose is None:
            return fx, fy
        dx, dy = fx - pose["x"], fy - pose["y"]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return fx, fy
        return round(fx + dx / d * size / 2, 4), round(fy + dy / d * size / 2, 4)

    def _set_state_quiet(self, lid: str, state: str, **kw) -> None:
        try:
            self.log.set_state(lid, state, plan_sha256=self.plan_sha, **kw)
        except TransitionError as exc:
            self.say(f"  (job log: {exc})")

    # ── execution ────────────────────────────────────────────────────────
    def stop(self, reason: str = "stop requested") -> dict:
        """Stop the wheels and lift the pen, whatever else is happening (SF-5)."""
        try:
            self.nav.stop()
        except Exception as exc:            # still stop through the topics below
            self.say(f"  (navigation stop failed: {exc})")
        self.io.stop_motion()
        return {"stopped": True, "pen": "up", "reason": reason, "pose": self.io.pose()}

    def execute_line(self, line_id: str) -> dict:
        """Draw one Approved line. The implementation behind the mark_line tool."""
        lid = line_id.strip().upper()
        refusal = self.line_refusal(lid) or self.motion_refusal()
        if refusal:
            return {"line_id": lid, "refused": refusal}
        ln = self.plan_line(lid)
        self.nav.preview(line_id=lid)           # so that the next reports are about this route
        objs = self.objects_present()
        if objs:
            return {"line_id": lid, "status": "stopped", "progress_m": ln.get("resume_from_m", 0.0),
                    "reason": "unexpected object before the start", "object": objs[0]}
        if not self._lock.acquire(blocking=False):
            return {"line_id": lid, "refused": "another line is still running"}
        try:
            return self._run_line(lid, ln)
        finally:
            self._lock.release()

    def _run_line(self, lid: str, ln: dict) -> dict:
        self.log.set_state(lid, "Running", plan_sha256=self.plan_sha)
        self.current_line = lid
        self._set_job_state("running")
        self.publish_state()
        choice = self._tuner_choose(lid)
        self.io.start_line_check()
        started = self.clock()
        box: dict = {}

        def work():
            try:
                box["result"] = self.nav.execute_line(lid)
            except Exception as exc:
                box["result"] = {"line_id": lid, "status": "aborted", "progress_m": 0.0,
                                 "reason": f"executor error: {exc}"}

        worker = threading.Thread(target=work, daemon=True)
        worker.start()
        stop_reason = None
        last_progress, next_progress = None, self.clock()
        while worker.is_alive():
            self._log_rejections(lid)
            if self.clock() >= next_progress:     # so a killed agent can resume (AG-5, PL-5)
                next_progress = self.clock() + self.s.progress_log_s
                live = getattr(self.nav, "drawn_intervals", None)
                drawn = live(lid) if live else None
                if drawn and drawn != last_progress:
                    self.log.record_progress(lid, drawn)
                    last_progress = drawn
            if self.interrupted:
                stop_reason = self.interrupted
            elif self.objects_present():
                stop_reason = "unexpected object"
            else:
                stop_reason = self.localization_refusal()
            if stop_reason:
                self.stop(stop_reason)
                break
            self.sleep(self.s.poll_s)
        worker.join(self.s.stop_join_s)
        self._log_rejections(lid)
        result = box.get("result") or {"line_id": lid, "status": "aborted", "progress_m": 0.0,
                                       "reason": "executor did not return after stop"}
        result = dict(result)
        if stop_reason and result.get("status") == "done":
            stop_reason = None                  # it finished in the same instant
        if stop_reason:
            result["status"] = "stopped"
            result["reason"] = stop_reason if not result.get("reason") else f"{stop_reason}; {result['reason']}"
        objs = self.objects_present()
        if result["status"] != "done" and objs:
            result["object"] = objs[0]
            self.stop("unexpected object")      # make sure, whatever the executor did
        camera = camera_summary(self.io.stop_line_check())
        result["camera"] = camera
        line_check = self._wait_line_summary(started)
        if line_check is not None:
            result["line_check_summary"] = line_check
        tuned = self._tuner_update(choice, lid, ln, result, line_check)
        if tuned is not None:
            result["tuner"] = tuned
        if result["status"] == "done":
            accuracy = {k: result[k] for k in ("end_error_m", "lateral_rms_mm", "lateral_max_mm",
                                               "heading_error_deg") if k in result}
            measured = {"executor": accuracy, "camera": camera, "line_check_summary": line_check}
            if tuned is not None:
                measured["tuner"] = tuned
            self.log.set_state(lid, "Done", progress_m=ln["length_m"], plan_sha256=self.plan_sha,
                               accuracy=measured, sensor_reading=json.dumps(measured))
        else:
            # An attempt that drew nothing (e.g. the executor refused to start) keeps the resume
            # point and the drawn intervals of the earlier attempts: W3 reports progress 0 for it,
            # and logging that erased them, so the line was drawn again from the start (live S5,
            # W7 2026-11-21).
            nothing_drawn = "drawn_m" in result and not float(result.get("drawn_m") or 0.0)
            progress = None if nothing_drawn else float(result.get("progress_m", 0.0))
            drawn = result.get("drawn_intervals") or self.log.drawn_intervals().get(lid)
            self.log.set_state(lid, "Aborted", progress_m=progress,
                               note=result.get("reason", ""), plan_sha256=self.plan_sha,
                               accuracy={"camera": camera, "line_check_summary": line_check},
                               drawn_intervals=drawn,
                               abort_code=result.get("abort_code", ""))
        self.current_line = None
        self.publish_state()
        return result

    # ── line tuner (Claude, 2026-11-30) ─────────────────────────────────
    def _tuner_choose(self, lid: str) -> dict | None:
        """Before a line: let the tuner pick the drawing settings and put them in force.
        Whatever goes wrong here, the line is drawn with the settings already in force."""
        if self.tuner is None:
            return None
        try:
            from line_tuner import describe
            choice = self.tuner.choose()
            applied = self.nav.apply_draw_settings(choice["settings"])
            if applied is None:
                return None                 # this navigation backend has no such settings
            choice["applied"] = applied
            self.say(f"Line tuner, {lid}: {describe(applied)} ({choice['phase']})")
            return choice
        except Exception as exc:
            self.say(f"Line tuner skipped for {lid}: {exc}")
            return None

    def _pen_lost_steps(self) -> int | None:
        """The largest error of the pen stage's step count at the pen-ups of this line; None
        when the firmware does not report it. The status with the last pen-up may still be on
        its way (it comes five times a second)."""
        take = getattr(self.io, "pen_up_errors", None)
        if take is None or take() is None:
            return None
        deadline = self.clock() + 0.6
        while not take() and self.clock() < deadline:
            self.sleep(self.s.poll_s)
        errors = take()
        return max(errors, key=abs) if errors else None

    def _tuner_update(self, choice: dict | None, lid: str, ln: dict, result: dict,
                      line_check: dict | None) -> dict | None:
        """After a line: score it from the camera's summary and tell the tuner."""
        if self.tuner is None or choice is None:
            return None
        try:
            from line_tuner import line_reward
            lost = self._pen_lost_steps()
            if result.get("status") == "done":
                reward, parts = line_reward(line_check, lost)
            else:
                reward, parts = None, {"not_scored": f"the line was {result.get('status')}"}
            info = {"line_id": lid, "length_m": ln.get("length_m"), "status": result.get("status"),
                    "plan_sha256": self.plan_sha, "applied": choice.get("applied"),
                    "executor": {k: result[k] for k in ("lateral_rms_mm", "lateral_max_mm",
                                                        "end_error_m") if k in result},
                    "darkness_mean": (line_check or {}).get("darkness_mean"),
                    "width_mm_mean": (line_check or {}).get("width_mm_mean")}
            self.tuner.update(choice, reward, parts, info)
            if reward is None:
                self.say(f"Line tuner, {lid}: not scored ({parts.get('not_scored')})")
            else:
                lost_text = "not reported" if parts["lost_steps"] is None else str(parts["lost_steps"])
                self.say(f"Line tuner, {lid}: score {reward:.3f} (ink {parts['ink_fill']:.2f}, "
                         f"waviness {parts['waviness_rms_mm']:.2f} mm, width unevenness "
                         f"{parts['width_unevenness']:.3f}, pen steps off {lost_text})")
            return {"settings": choice.get("applied") or choice["settings"], "phase": choice["phase"],
                    "reward": reward, "parts": parts}
        except Exception as exc:
            self.say(f"Line tuner: {lid} not recorded: {exc}")
            return None

    def _log_rejections(self, lid: str) -> None:
        """LC-3: localizer updates rejected by the gate during the line go to the job log."""
        take = getattr(self.io, "take_rejections", None)
        for ev in (take() if take else []):
            self.log.record_rejection(lid, ev)

    def _wait_line_summary(self, started: float) -> dict | None:
        """W4's /line_check/summary for this line: the first one received after the line
        started. It comes at pen-up, so allow summary_wait_s after the executor returns."""
        running = getattr(self.io, "line_check_running", None)
        deadline = self.clock() + (self.s.summary_wait_camera_s if running is not None and running()
                                   else self.s.summary_wait_s)
        while True:
            summary, received = self.io.line_summary()
            if summary is not None and received is not None and received >= started:
                return summary
            if self.clock() >= deadline:
                return None
            self.sleep(self.s.poll_s)

    # ── the whole job ────────────────────────────────────────────────────
    def run_job(self, line_ids: list[str] | None = None) -> dict:
        """'Mark all the lines' (or just line_ids): plan, show, then ask and draw line by line."""
        if line_ids:
            unknown = [i for i in line_ids if self.mission.line(i) is None]
            if unknown:
                return self.refused("start_marking_job", {"line_ids": line_ids},
                                    f"unknown line(s) {unknown}; the drawing has {sorted(self.mission.lines)}")
            line_ids = [self.mission.line(i)["id"] for i in line_ids]
        refusal = self.motion_refusal()
        if refusal:
            return self.refused("start_marking_job", {"line_ids": line_ids}, refusal)
        if not self._job_lock.acquire(blocking=False):
            return self.refused("start_marking_job", {"line_ids": line_ids}, "another job is still open")
        try:
            return self._run_job(line_ids)
        except JobInterrupted as exc:
            self._revoke_approvals()
            return self._job_report(f"aborted by {exc}")
        finally:
            self._job_lock.release()

    def _run_job(self, line_ids: list[str] | None) -> dict:
        self.make_plan(line_ids)
        self.say(self.plan_summary())
        excluded: set[str] = set()              # skipped or declined in this job
        outcome = "finished"
        drawn = 0
        clean = not [u for u in self.plan["unplannable"]        # could every asked line be planned?
                     if (not line_ids or u["id"] in line_ids) and self.log.state(u["id"]) != "Done"]
        while True:
            queue = [i for i in self.plan["order"] if i not in excluded and self.log.state(i) != "Done"]
            if not queue:
                break
            lid = queue[0]
            answer = self.ask_permission(lid)
            if answer == "abort":
                outcome = "aborted by the operator"
                break
            if answer in ("n", "skip"):
                excluded.add(lid)
                clean = False
                continue
            result = self.execute_line(lid)
            self._raise_if_interrupted()
            if "refused" in result:
                self.log.record_refusal("mark_line", {"line_id": lid}, result["refused"])
                self.say(f"{lid} refused: {result['refused']}")
                outcome = f"stopped: {result['refused']}"
                break
            if result["status"] == "done":
                drawn += 1
                ex = {k: result[k] for k in ("end_error_m", "lateral_rms_mm") if k in result}
                self.say(f"{lid} done ({result['progress_m']:.2f} m). Executor: {ex}. "
                         f"Camera: {result['camera']}")
                continue
            clean = False
            next_step = self._after_stop(lid, result, line_ids, excluded)
            if next_step == "abort":
                outcome = "aborted by the operator"
                break
        home = (self.return_to_dock(clean and drawn > 0)
                if outcome == "finished" and self.s.return_to_dock else None)
        report = self._job_report(outcome)
        if home is not None:
            report["return_to_dock"] = home
        return report

    def return_to_dock(self, clean: bool) -> dict:
        """After a finished job, drive back to the dock with the pen up (2026-11-28).

        clean (every planned line of the job drawn, none stopped, skipped or declined): drive
        without asking, but never clear a stop to do it. Otherwise ask first, because the car
        stopped for a reason. The checks are a line's: motion_refusal, no unexpected object,
        and the runner watches the drive. After a stopped drive, only a recorded yes retries.
        RETURN_TO_DOCK=0 turns it off."""
        d = self.mission.dock
        x, y = float(d["x"]), float(d["y"])
        if not self.nav.can_go_to():
            return {"status": "skipped", "reason": "the navigation module has no go_to()"}
        pose = self.io.pose()
        if pose and math.hypot(pose["x"] - x, pose["y"] - y) <= self.s.arrive_radius_m:
            return {"status": "done", "reason": "already at the dock"}
        yes = False                             # a recorded yes for the next attempt
        if clean:
            self.say(f"All lines finished: driving back to the dock {fmt_xy((x, y))} with the pen up.")
        else:
            yes = self._ask_dock(f"Drive back to the dock {fmt_xy((x, y))} with the pen up? [y/n] ",
                                 {"y": "y", "yes": "y", "n": "n", "no": "n", "a": "n", "abort": "n"}) == "y"
            if not yes:
                return {"status": "declined", "reason": "the operator said no"}
        while True:
            refusal = self.motion_refusal()
            if not refusal:
                self.nav.preview(goal=(x, y))
            objs = self.objects_present()
            if not refusal and objs:
                refusal = self.object_text(objs[0])
            if refusal:
                result = {"status": "refused", "reason": refusal}
            else:
                self._set_job_state("returning")
                result = self.drive_to(x, y, clear_stop=yes)
            self._raise_if_interrupted()
            if result.get("status") == "done":
                p = self.io.pose()
                where = f" at {fmt_xy((p['x'], p['y']))}" if p else ""
                self.say(f"Back at the dock{where}.")
                self.log.record_note("-", f"returned to the dock{where}", "return_to_dock")
                return result
            self.say(f"The drive back to the dock stopped: {result.get('reason')}")
            if self._ask_dock("Dock drive: [r]etry / [s]tay here ",
                              {"r": "retry", "retry": "retry", "y": "retry", "yes": "retry",
                               "s": "stay", "stay": "stay", "n": "stay", "no": "stay",
                               "a": "stay", "abort": "stay"}) == "stay":
                return result
            yes = True

    def _ask_dock(self, prompt: str, options: dict[str, str]) -> str:
        self._set_job_state("waiting_for_operator")
        answer = self.ask_choice(prompt, options)
        self.log.record_answer("-", prompt.strip(), answer, self.plan_sha or "")
        return answer

    def drive_to(self, x: float, y: float, clear_stop: bool) -> dict:
        """A pen-up drive, watched like a line: Ctrl+C, an unexpected object or lost
        localization stops it, whatever the executor does. clear_stop needs a recorded yes."""
        if not self._lock.acquire(blocking=False):
            return {"status": "refused", "reason": "another line or drive is still running"}
        try:
            box: dict = {}

            def work():
                try:
                    box["result"] = dict(self.nav.go_to(x, y, clear_stop=clear_stop))
                except Exception as exc:
                    box["result"] = {"status": "aborted", "reason": f"executor error: {exc}"}

            worker = threading.Thread(target=work, daemon=True)
            worker.start()
            why = None
            while worker.is_alive():
                objs = self.objects_present()
                why = (self.interrupted or (self.object_text(objs[0]) if objs else None)
                       or self.localization_refusal())
                if why:
                    self.stop(why)
                    break
                self.sleep(self.s.poll_s)
            worker.join(self.s.stop_join_s)
            result = box.get("result") or {"status": "aborted",
                                           "reason": "executor did not return after stop"}
            if why and result.get("status") != "done":
                result["reason"] = f"{why}; {result['reason']}" if result.get("reason") else why
            return result
        finally:
            self._lock.release()

    def _after_stop(self, lid: str, result: dict, line_ids, excluded: set[str]) -> str:
        """A line stopped early: ask the operator and act. Returns 'abort' or 'continue'."""
        if "object" in result:
            decision = self.handle_object(lid, result["object"])
        else:
            self.say(f"{lid} stopped at {float(result.get('progress_m', 0)):.2f} m: {result.get('reason')}")
            decision = self.ask_choice("[r]etry from there / [s]kip this line / [a]bort job ",
                                       {"r": "wait", "retry": "wait", "yes": "wait", "y": "wait",
                                        "s": "skip", "skip": "skip", "a": "abort", "abort": "abort"})
            self.log.record_answer(lid, "line stopped: retry/skip/abort", decision, self.plan_sha)
            if decision == "skip":
                self._set_state_quiet(lid, "Skipped", note="operator skipped it after a stop")
        if decision == "abort":
            return "abort"
        if decision == "skip":
            excluded.add(lid)
            return "continue"
        old = self.plan
        self.make_plan(line_ids, exclude=excluded)
        if decision == "plan":
            self.say(self.plan_diff(old, self.plan))
            self.say(self.plan_summary())
        else:
            ln = self.plan_line(lid)
            where = f" from {ln['resume_from_m']:.2f} m" if ln and ln.get("resume_from_m") else ""
            self.say(f"Re-planned to resume {lid}{where}.")
        return "continue"

    def _job_report(self, outcome: str) -> dict:
        self._set_job_state("finished" if outcome == "finished" else "aborted"
                            if outcome.startswith("aborted") else "stopped")
        summary = self.log.summary(list(self.mission.lines))
        report = {"outcome": outcome, "states": summary["states"], "done": summary["done"],
                  "remaining": summary["remaining"], "skipped": summary["skipped"],
                  "plan_sha256": self.plan_sha}
        self.say(f"Job {outcome}. Done: {summary['done'] or '-'}; skipped: {summary['skipped'] or '-'}; "
                 f"remaining: {summary['remaining'] or '-'}.")
        return report

    # ── start-up and job state ───────────────────────────────────────────
    def resolve_running_lines(self) -> None:
        """A line still Running at start-up was cut off by a restart: the operator decides (AG-5)."""
        for lid in self.log.ids_in("Running"):
            rec = self.log.latest()[lid]
            # The Running record's progress_m is where the line started; the progress records
            # say how much was drawn (W8: the prompt said "0.00 m" for a line drawn to 0.40 m).
            logged = self.log.drawn_intervals().get(lid) or []
            p = sum(abs(b - a) for a, b in logged) or float(rec.get("progress_m", 0.0))
            decision = self.ask_choice(
                f"{lid} was Running when the agent last stopped (last recorded {p:.2f} m drawn). "
                f"[r]esume it later / [d]one, it was finished / [s]kip it ",
                {"r": "resume", "resume": "resume", "yes": "resume", "y": "resume",
                 "d": "done", "done": "done", "s": "skip", "skip": "skip"})
            self.log.record_startup(lid, decision)
            if decision == "done":
                self.log.set_state(lid, "Done", note="operator said it was finished (after a restart)")
            else:
                drawn = self.log.drawn_intervals().get(lid) or []
                drawn = self._extend_to_pen_tip(lid, drawn)
                done_m = round(sum(abs(b - a) for a, b in drawn), 4)
                self.log.set_state(lid, "Aborted", progress_m=done_m or None, note="cut off by a restart",
                                   drawn_intervals=drawn or None)
                if decision == "skip":
                    self.log.set_state(lid, "Skipped", note="operator skipped it after a restart")

    def _settled_pose(self) -> dict | None:
        """The live pose for a restart, waiting up to resume_pose_wait_s for the first
        /odometry/global after start-up. None if there is no fresh pose."""
        deadline = self.clock() + self.s.resume_pose_wait_s
        while True:
            pose = self.io.pose()
            if pose is not None and pose["age_s"] <= self.s.loc_max_age_s:
                return pose
            if self.clock() >= deadline:
                return None
            self.sleep(self.s.poll_s)

    def _extend_to_pen_tip(self, lid: str, drawn: list) -> list:
        """A killed agent's last progress record lags the pen: the wheels coast until the
        firmware's cmd_vel timeout and the record is written every progress_log_s, so the
        pen draws a few cm more than logged (live S6: 4 cm drawn twice). Where the pen
        tip is now, projected onto the line, is how far the pen really got. The drawn
        interval nearest to it is extended to it (the further of the two, clamped to the
        line). Only when the tip is on the line (within resume_tip_lateral_m) and next to
        an interval drawn already (within resume_tip_reach_m): a pen that was never put
        down drew nothing. AG-5, PL-5; W8, 2026-11-21."""
        line = self.mission.line(lid)
        if not drawn or line is None:
            return drawn
        pose = self._settled_pose()
        if pose is None:
            self.say(f"  (no live pose; {lid} resumes from the logged progress)")
            return drawn
        tip = pen_tip_position(pose["x"], pose["y"], pose["heading_deg"])
        s, lateral = project_on_polyline(line["points"], tip)
        if lateral > self.s.resume_tip_lateral_m:
            return drawn
        ivs = sorted([float(min(a, b)), float(max(a, b))] for a, b in drawn)
        gap = [max(a - s, s - b, 0.0) for a, b in ivs]
        k = min(range(len(ivs)), key=gap.__getitem__)
        if gap[k] == 0.0 or gap[k] > self.s.resume_tip_reach_m:
            return drawn                     # inside what is logged, or too far to be this stroke
        a, b = ivs[k]
        ivs[k] = [round(min(a, s), 4), round(max(b, s), 4)]
        self.say(f"  {lid}: the pen tip is at {s:.3f} m along the line; the last record said "
                 f"{a:.3f}-{b:.3f} m. Resuming from the pen tip.")
        return ivs

    def state_dict(self) -> dict:
        summary = self.log.summary(list(self.mission.lines))
        states = dict(summary["states"])
        for u in (self.plan or {}).get("unplannable", []):
            if states.get(u["id"]) not in ("Done", "Skipped"):
                states[u["id"]] = "Unplannable"
        latest = self.log.latest()
        order = (self.plan or {}).get("order", [])
        ids = order + [i for i in self.mission.lines if i not in order]
        lines = [{"id": i, "status": states.get(i, "unknown"),
                  "progress_m": latest.get(i, {}).get("progress_m", 0.0),
                  "length_m": self.mission.lines[i]["length_m"]} for i in ids]
        # Keys W1's job page shows: plan, state, current_line, pose, last_object_event,
        # lines[{id, status}]. "states" (a dict) is kept for scripts.
        return {"plan": self.mission.name, "state": self.job_state,
                "current_line": self.current_line, "pose": self.io.pose(),
                "last_object_event": self.last_object_event or summary["last_object_event"],
                "lines": lines, "states": states, "order": order,
                "mission_sha256": self.mission.sha256, "plan_sha256": self.plan_sha,
                "stamp": time.time()}

    def publish_state(self) -> None:
        try:
            self.io.publish_job_state(self.state_dict())
        except Exception as exc:            # the web page is nice to have; never stop a job for it
            self.say(f"  (/job/state publish failed: {exc})")

    # ── queries for the tools ────────────────────────────────────────────
    def work_zone(self, line_id: str | None = None) -> dict:
        """Where the robot is relative to the next (or given) line, from the live pose (G6)."""
        pose = self.io.pose()
        if pose is None:
            return {"error": "no localization: nothing received on /odometry/global"}
        tip = pen_tip_position(pose["x"], pose["y"], pose["heading_deg"])
        result = {"robot": {k: pose[k] for k in ("x", "y", "heading_deg")},
                  "pen_tip": [round(tip[0], 3), round(tip[1], 3)],
                  "inside_drawing": self.mission.inside(pose["x"], pose["y"]),
                  "localization_ok": self.localization_refusal() is None,
                  "localization_problem": self.localization_refusal()}
        if line_id:
            line = self.mission.line(line_id)
            if line is None:
                return {"error": f"unknown line {line_id!r}", "known_ids": sorted(self.mission.lines)}
            lid = line["id"]
        else:
            remaining = [i for i in (self.plan or {}).get("order", []) if self.log.state(i) not in ("Done", "Skipped")]
            if not remaining:
                remaining = [i for i in self.mission.lines if self.log.state(i) not in ("Done", "Skipped")]
            if not remaining:
                result["next_line"] = None
                result["note"] = "no lines left to draw"
                return result
            lid = remaining[0]
            line = self.mission.lines[lid]
        planned = self.plan_line(lid)
        target = planned["approach"] if planned else line["points"][0]
        ref = (pose["x"], pose["y"]) if planned else tip
        d = math.dist(ref, target)
        state = "arrived" if d <= self.s.arrive_radius_m else "in_zone" if d <= self.s.zone_radius_m else "outside"
        result.update({"next_line" if not line_id else "line_id": lid, "state": state,
                       "target": target, "target_kind": "planned approach point" if planned else "line start (no plan yet)",
                       "distance_m": round(d, 3), "line_state": self.log.state(lid) or "unknown",
                       "zone_radius_m": self.s.zone_radius_m})
        return result
