#!/usr/bin/env python3
"""S4: a person walks across the path during a line (SF-3, SF-4, pen lifted).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

When L1 has been drawn to 0.3 m, a person (radius 0.15 m) starts 0.6 m to the
side of the line, 0.8 m ahead of the robot, and walks across at 0.15 m/s (slow, so it is still in the path when the operator answers) to
0.6 m on the other side, then stands there. The scripted operator answers the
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

        def walk_in(sysm):
            x, y, _ = sysm.true_pose()
            here = np.array([x, y])
            start, end = here + 0.8 * u + 0.6 * n, here + 0.8 * u - 0.6 * n
            sysm.insert_object("person", float(start[0]), float(start[1]), size_m=0.3,
                               path=[end.tolist()], speed=0.15)

        op = ScriptedOperator(rules=[Rule("object", "*", "wait")], run_dir=run_dir)
        system.converse("mark L1", op, triggers=[Trigger(progress_at_least(ln["id"], 0.3), walk_in)])
        system.shutdown()
        evts = checks.events(run_dir)
        gt = checks.gt_pose(run_dir)
        out = RunOutcome(run_dir)
        oi = checks.first(evts, event="object")
        out.checks["SF-1_person_reported"] = oi is not None
        if oi is None:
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
        out.evidence = {"t_report": t_obj, "clear_from": clear_from, "resume": resume, "clearance_m": clearance}
        return out


if __name__ == "__main__":
    main(S4)
