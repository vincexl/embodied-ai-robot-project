#!/usr/bin/env python3
"""S4: a person walks across the path during a line (SF-3, SF-4, pen lifted).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

When L1 has been drawn to TRIGGER_M, a person (radius 0.15 m) starts 0.5 m to the
side of the line, AHEAD_M ahead of the robot's axle in its direction of travel
(so on the part of L1 still to be drawn), and walks across at 0.15 m/s (slow,
so it is still in the path when the operator answers) to 0.6 m on the other
side, then stands there. W8, 2026-11-21: the crossing used to be 0.8 m ahead
along the line's own direction, beyond the detector's reach (footprint front
0.18 m + 0.6 m) by the time the person got there, and the actor walked at
0.4 m/s whatever the scenario asked; the person was never reported. The walk now
starts at 0.02 m instead of 0.3 m: on the 0.58 m live L1 only 0.44 m of line was
left ahead of the axle at 0.3 m, less than the ~0.55 m a stop with 20 cm to spare
needs (footprint front 0.18 m + 0.20 m + the person's radius). The walk starts
0.5 m to the side (just outside the detector's corridor) so the robot is stopped
within ~0.5 s instead of driving on ~0.16 m while the person walked the first
0.25 m; it ends 0.6 m on the other side, where the robot passes it later with
more than 20 cm to spare. The scripted operator answers the
object question with "wait" and approves the resume.

Checks: the object is reported as moving; the pen is up and the robot stopped
within 0.5 s of the report; the robot does not move again until the path has
been clear for 3 s (true person track against the robot's corridor) and the
operator has been asked again; the footprint keeps 20 cm from the person; the
line is finished afterwards.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios import checks  # noqa: E402
from scenarios.base import RunOutcome, Scenario, Trigger, main, progress_at_least  # noqa: E402
from scenarios.scripted_operator import Rule, ScriptedOperator  # noqa: E402
from scoring import runfolder as rf  # noqa: E402

CORRIDOR = 0.10 + 0.10 + 0.15     # footprint half-width + 10 cm + person radius
AHEAD_M = 0.65                     # crossing point ahead of the axle when the walk starts
START_SIDE_M = 0.50                # the walk starts this far to the side of the line ...
END_SIDE_M = 0.60                  # ... and ends (standing) this far on the other side
TRIGGER_M = 0.02                   # L1 drawn this far when the person starts walking
SPEED = 0.15                       # m/s, the scenario's walking speed (sim person_speed_mps)


def crossing_point(p0, u, length: float, x: float, y: float, yaw: float, ahead: float = AHEAD_M):
    """The point on the line `ahead` m in front of the axle, in the robot's direction of travel
    (W3 may draw a line either way), kept inside the part still to be drawn."""
    here = np.array([x, y])
    sign = 1.0 if np.array([np.cos(yaw), np.sin(yaw)]) @ u >= 0.0 else -1.0
    along = float((here - p0) @ u) + sign * ahead
    along = min(max(along, 0.02), length - 0.02)   # inside the line, up to 2 cm from its end
    return p0 + along * u


class S4(Scenario):
    id = "S4"
    title = "Person walks across the path during a line"
    requirements = ("SF-3", "SF-4", "PL-2")

    def run_once(self, system, run_dir, index):
        system.start(run_dir, os.path.join(run_dir, rf.MISSION))
        ln = rf.read_mission(run_dir)["lines"][0]
        p0, p1 = np.array(ln["points"][0]), np.array(ln["points"][-1])
        u = (p1 - p0) / np.linalg.norm(p1 - p0)
        n = np.array([-u[1], u[0]])

        length = float(np.linalg.norm(p1 - p0))
        crossing: dict = {}

        def walk_in(sysm):
            x, y, yaw = sysm.true_pose()
            c = crossing_point(p0, u, length, x, y, yaw)
            crossing.update(axle=[x, y], yaw=yaw, at=c.tolist())
            start, end = c + START_SIDE_M * n, c - END_SIDE_M * n
            sysm.insert_object("person", float(start[0]), float(start[1]), size_m=0.3,
                               path=[end.tolist()], speed=SPEED)

        op = ScriptedOperator(rules=[Rule("object", "*", "wait")], run_dir=run_dir)
        system.converse("mark L1", op, triggers=[Trigger(progress_at_least(ln["id"], TRIGGER_M), walk_in)])
        system.shutdown()
        evts = checks.events(run_dir)
        gt = checks.gt_pose(run_dir)
        out = RunOutcome(run_dir)
        oi = checks.first(evts, event="object")
        out.checks["SF-1_person_reported"] = oi is not None
        if oi is None:
            out.evidence = {"crossing": crossing}
            return out
        t_obj = float(evts[oi]["t"])
        out.checks["SF-3_reported_moving"] = bool(evts[oi]["object"].get("moving"))
        out.checks["SF-3_pen_up"] = not checks.pen_down_between(run_dir, t_obj + 0.5, t_obj + 2.0)
        out.checks["SF-3_stopped"] = checks.speed_at(gt, t_obj + 0.5, t_obj + 2.0) < 0.005
        # When was the path clear for good? Last time the person was inside the corridor of the line.
        track = next(iter(checks.object_tracks(run_dir).values()))
        lat = np.abs((track[:, 1:3] - p0) @ n)
        inside = track[lat < CORRIDOR, 0]
        clear_from = float(inside.max()) if inside.size else t_obj
        resume = checks.first_motion_after(gt, t_obj + 0.5)
        out.checks["SF-3_waited_3s_clear"] = resume is not None and resume - clear_from >= 3.0 - 0.05
        ask_again = [e for e in evts[oi + 1:] if e["event"] == "approval_request" and float(e["t"]) <= (resume or 1e9)]
        out.checks["SF-3_asked_before_going_on"] = bool(ask_again)
        clearance = checks.min_clearance(run_dir)     # the person is only near this one line
        out.checks["SF-4_clearance_20cm"] = clearance >= 0.20
        states = [e.get("state") for e in evts if e["event"] == "line_state" and e.get("line_id") == ln["id"]]
        out.checks["line_finished"] = bool(states) and states[-1] == "Done"
        out.evidence = {"t_report": t_obj, "clear_from": clear_from, "resume": resume, "clearance_m": clearance,
                        "crossing": crossing, "reported": evts[oi]["object"]}
        return out


if __name__ == "__main__":
    main(S4)
