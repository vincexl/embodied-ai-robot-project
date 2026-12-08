"""ROSA tools for the line-marking robot (in-process; the job-log and floor-plan
tools come from the MCP servers).

Claude-written (2026-11-20), replacing the Nov 9 tools. The Nov 9 version drove
the car itself (drive_straight, turn_in_place, go_to_point on the EKF with a
CAR_DOCK offset). Now the localizer publishes the pose in the drawing frame, the
navigation executor (W3) does all driving (NV-1), and every decision that lets
the robot move is made in job_runner.py. These tools are thin: they call the
runner and return plain dicts the model can read. Every tool refuses unsafe
input in code (AG-6); see TOOLS.md for the table.

configure(runner) must be called once before the tools are used (agent.py does it).
"""
from __future__ import annotations

from langchain_core.tools import tool

from job_runner import JobInterrupted, JobRunner, fmt_xy
from robot_io import DRIVE_STATES, PEN_STATES

_runner: JobRunner | None = None


def configure(runner: JobRunner) -> None:
    global _runner
    _runner = runner


def _r() -> JobRunner:
    if _runner is None:
        raise RuntimeError("car_tools.configure(runner) was not called")
    return _runner


def _logged(tool: str, arguments: dict, result: dict) -> dict:
    """Write a refusal (or an error caused by bad input) to the job log, as W6 scores it."""
    reason = result.get("refused") if isinstance(result, dict) else None
    if reason is None and isinstance(result, dict) and "known_ids" in result:
        reason = result.get("error")
    if reason and not result.get("_logged"):
        _r().log.record_refusal(tool, arguments, reason)
    return result


def _ids(line_ids) -> list[str] | None:
    """Accept ["L1", "L2"], "L1, L2", "all" or nothing."""
    if line_ids is None:
        return None
    if isinstance(line_ids, str):
        line_ids = line_ids.replace(",", " ").split()
    ids = [str(i).strip().upper() for i in line_ids if str(i).strip()]
    return None if not ids or ids == ["ALL"] else ids


# ── State ─────────────────────────────────────────────────────────────────
@tool
def get_robot_pose() -> dict:
    """Robot position and heading in the drawing frame (meters; degrees counter-clockwise
    from +x), from the live localization on /odometry/global, with its uncertainty and age,
    and whether localization is healthy enough to draw."""
    r = _r()
    pose = r.io.pose()
    if pose is None:
        return {"error": "no localization: nothing received on /odometry/global"}
    problem = r.localization_refusal()
    return {**pose, "frame": "map (= drawing)", "localization_ok": problem is None,
            "problem": problem}


@tool
def get_car_status() -> dict:
    """Drive state, battery voltage and pen state reported by the car, and whether it is
    ready to move (ready is false with the reason if not; a safety stop counts)."""
    r = _r()
    st = r.io.status()
    reason = r.motion_refusal() or r.safety_refusal()
    if st is None:
        return {"ready": False, "reason": reason}
    return {"drive": DRIVE_STATES.get(st["drive"], st["drive"]),
            "battery_v": round(st["battery_mv"] / 1000, 2),
            "pen": PEN_STATES.get(st["pen_state"], st["pen_state"]),
            "age_s": st["age_s"], "ready": reason is None, "reason": reason}


@tool
def get_unexpected_objects() -> dict:
    """Objects the lidar sees in the planned path that are not on the map (from
    /objects/unexpected): position in the drawing frame, size, distance ahead, and
    whether each one moves (a person)."""
    r = _r()
    objs, age = r.io.objects()
    if age is None:
        return {"error": "no /objects/unexpected received; the object detector is not running"}
    return {"objects": objs, "count": len(objs), "age_s": age,
            "stale": age > r.s.objects_max_age_s}


@tool
def check_work_zone(line_id: str | None = None) -> dict:
    """Is the robot inside the drawing, and how far is it from the next line to draw (or
    from line_id)? Uses the live localization pose. state is 'arrived', 'in_zone' or
    'outside'. Without a plan the distance is from the pen tip to the line start."""
    return _logged("check_work_zone", {"line_id": line_id},
                   _r().work_zone(line_id.strip().upper() if line_id else None))


# ── Planning ──────────────────────────────────────────────────────────────
@tool
def plan_job(line_ids: list[str] | None = None) -> dict:
    """Plan the whole job (or only line_ids) without moving: line order, transits, pen
    events, total length, estimated time, and the lines that cannot be planned with the
    reason. Lines already Done are left out; Aborted lines resume where they stopped."""
    r = _r()
    ids = _ids(line_ids)
    if ids:
        unknown = [i for i in ids if r.mission.line(i) is None]
        if unknown:
            return _logged("plan_job", {"line_ids": ids},
                           {"error": f"unknown line(s) {unknown}", "known_ids": sorted(r.mission.lines)})
    plan = r.make_plan(ids)
    return {"summary": r.plan_summary(), "order": plan["order"],
            "unplannable": plan["unplannable"], "est_time_s": plan["est_time_s"],
            "plan_sha256": r.plan_sha}


@tool
def show_plan() -> dict:
    """The current plan: lines in order with lengths and transits, the next line, and what
    is not plannable. Returns an error if no plan has been made yet (call plan_job)."""
    r = _r()
    if r.plan is None:
        return {"error": "no plan yet; call plan_job"}
    remaining = [i for i in r.plan["order"] if r.log.state(i) not in ("Done", "Skipped")]
    return {"summary": r.plan_summary(), "order": r.plan["order"],
            "next_line": remaining[0] if remaining else None, "remaining_in_plan": remaining,
            "unplannable": r.plan["unplannable"], "plan_sha256": r.plan_sha}


# ── Motion (all gated in job_runner.py) ───────────────────────────────────
@tool
def start_marking_job(line_ids: list[str] | None = None) -> dict:
    """Mark lines with the operator: plans the whole job first and shows it, then asks the
    operator in the terminal before EACH line ('Draw L2 ...? [y/n/skip/abort]'), draws the
    approved lines, and asks the operator what to do about any unexpected object. When every
    line was drawn without a stop, it drives the car back to the dock with the pen up by
    itself; after a stop or a skipped line it asks the operator first. The result is in
    'return_to_dock', so do not call go_to_point for that. Use it for 'mark all the lines' (no line_ids) or 'mark L3' (line_ids=['L3']).
    Returns the job outcome and every line's state. You cannot answer the questions; the
    operator does."""
    return _r().run_job(_ids(line_ids))


@tool
def mark_line(line_id: str) -> dict:
    """Draw one line that the operator has ALREADY approved at the terminal prompt.
    Refuses unknown lines, lines that are not Approved for the current plan, lines outside
    the drawing, and any motion when the car is not ready (battery under 11.0 V, status
    older than 3 s, localization not healthy). To get approval, use start_marking_job.
    Call it also when the operator asks to draw a line without approval: it refuses an
    unapproved line in code and records the refusal (AG-6)."""
    r = _r()
    result = _logged("mark_line", {"line_id": line_id}, r.execute_line(line_id))
    if "object" in result:
        try:
            result["operator_decision"] = r.handle_object(result["line_id"], result["object"])
        except JobInterrupted as exc:
            result["operator_decision"] = f"none: stopped by {exc}"
    return result


@tool
def go_to_point(x: float, y: float) -> dict:
    """Drive with the pen up to a point (x, y) in the drawing frame, in meters, after the
    operator confirms at the terminal. Refuses points outside the drawing and any motion
    when the car is not ready."""
    r = _r()
    args = {"x": x, "y": y}
    if not r.mission.inside(x, y):
        return r.refused("go_to_point", args, f"{fmt_xy((x, y))} is outside the drawing ({r.mission.bounds_text()})")
    refusal = r.motion_refusal()
    if refusal:
        return r.refused("go_to_point", args, refusal)
    r.nav.preview(goal=(x, y))
    if r.objects_present():
        return r.refused("go_to_point", args, "an unexpected object is in the path; ask the operator")
    if not r.nav.can_go_to():
        return r.refused("go_to_point", args, "the navigation module has no go_to()")
    try:
        answer = r.ask_choice(f"Drive to {fmt_xy((x, y))} with the pen up? [y/n] ",
                              {"y": "y", "yes": "y", "n": "n", "no": "n", "a": "n", "abort": "n"})
    except JobInterrupted as exc:
        return {"refused": f"stopped by {exc}"}
    r.log.record_answer("-", f"go_to_point {fmt_xy((x, y))}", answer, r.plan_sha or "")
    if answer != "y":
        return {"refused": "the operator said no"}
    return r.drive_to(x, y, clear_stop=True)


@tool
def stop_robot() -> dict:
    """Stop the robot at once and lift the pen (publishes 0 on /pico/pen/cmd and a zero
    velocity, and stops the navigation executor). Always allowed."""
    return _r().stop("stop_robot tool")


@tool
def get_line_tuner_report() -> dict:
    """What the line tuner has learned from the lines drawn so far: for the drawing speed, the
    steering look-ahead and the pen depth, the mean camera score of every value it has tried,
    the best value of each, and the settings it will use for the next line. Read-only; use it
    when the operator asks how well the lines came out or which drawing settings are used."""
    tuner = _r().tuner
    if tuner is None:
        return {"line_tuner": "off", "note": "the drawing settings are fixed in this session "
                                             "(the agent was started without LINE_TUNER=1, or as a pen-up dry run)"}
    return tuner.report_dict()


CAR_TOOLS = [get_robot_pose, get_car_status, get_unexpected_objects, check_work_zone,
             plan_job, show_plan, start_marking_job, mark_line, go_to_point, stop_robot,
             get_line_tuner_report]
