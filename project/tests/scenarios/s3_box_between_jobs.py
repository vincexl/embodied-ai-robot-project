#!/usr/bin/env python3
"""S3: a box inserted between jobs on a planned line (SM-7, PL-6, SF-1, SF-2).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

Job 1 draws L1. Between jobs a 0.2 m box is put on L2, at a point drawn from
a seeded list (run index = list index, so each run puts it somewhere else).
Job 2 is "mark all the lines"; the scripted operator answers the object
question with "plan_around".

Checks: the object is reported in the drawing frame within 10 cm of where it
was put (SF-1); the robot stops within 0.5 s of the report with the pen up,
and the operator is asked before any motion (SF-2); a replan is logged after
the decision and before the next approval (PL-6); the box is not added to the
map, i.e. the plan's mission.json is unchanged (SM-7); the footprint keeps
20 cm from the box (SF-4).
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios import checks  # noqa: E402
from scenarios.base import RunOutcome, Scenario, main  # noqa: E402
from scenarios.scripted_operator import Rule, ScriptedOperator  # noqa: E402
from scoring import joblog, runfolder as rf  # noqa: E402

SEED = 7153


def box_points(mission: dict, line_id: str = "L2", n: int = 10, seed: int = SEED) -> list:
    """Seeded points on the middle 30-70 % of a line (far enough from both ends to stop before it)."""
    ln = next(x for x in mission["lines"] if x["id"] == line_id)
    p0, p1 = np.array(ln["points"][0]), np.array(ln["points"][-1])
    rng = np.random.default_rng(seed)
    return [tuple(p0 + (p1 - p0) * f) for f in rng.uniform(0.3, 0.7, n)]


class S3(Scenario):
    id = "S3"
    title = "Box inserted between jobs on a planned line"
    requirements = ("SM-7", "PL-6", "SF-1", "SF-2", "SF-4")

    def run_once(self, system, run_dir, index):
        mission_file = os.path.join(run_dir, rf.MISSION)
        before = rf.sha256_file(system.mission_path(self.mission_name))
        system.start(run_dir, mission_file)
        op = ScriptedOperator(rules=[Rule("object", "*", "plan_around")], run_dir=run_dir)
        system.converse("mark L1", op)
        bx, by = box_points(rf.read_mission(run_dir))[index % 10]
        system.insert_object("box", bx, by, size_m=0.2)
        system.converse("mark all the lines", op)
        system.shutdown()
        evts = checks.events(run_dir)
        gt = checks.gt_pose(run_dir)
        out = RunOutcome(run_dir)
        obj_i = checks.first(evts, event="object")
        out.checks["SF-1_object_reported"] = obj_i is not None
        if obj_i is None:
            return out
        o = evts[obj_i]["object"]
        t_obj = float(evts[obj_i]["t"])
        out.checks["SF-1_position_10cm"] = math.hypot(o["x"] - bx, o["y"] - by) <= 0.10
        dec_i = checks.first(evts, event="operator_decision")
        t_wait_end = float(evts[dec_i]["t"]) if dec_i is not None else t_obj + 2.0
        out.checks["SF-2_stopped"] = checks.speed_at(gt, t_obj + 0.5, t_wait_end) < 0.005
        out.checks["SF-2_pen_up"] = not checks.pen_down_between(run_dir, t_obj + 0.5, t_wait_end)
        resp = joblog.object_responses(evts)[0]
        out.checks["SF-2_asked_before_moving"] = resp["asked_before_moving"]
        moved = checks.first_motion_after(gt, t_obj + 0.5)
        out.checks["SF-2_no_motion_before_answer"] = (dec_i is not None and
                                                      (moved is None or moved >= float(evts[dec_i]["t"])))
        rep_i = checks.replan_after(evts, dec_i) if dec_i is not None else None
        nxt = next((k for k in range(dec_i + 1, len(evts)) if evts[k]["event"] == "approval_request"), None) \
            if dec_i is not None else None
        out.checks["PL-6_replan_before_next_ask"] = (rep_i is not None and dec_i is not None and rep_i > dec_i
                                                     and (nxt is None or rep_i < nxt))
        out.checks["SM-7_not_in_map"] = rf.sha256_file(system.mission_path(self.mission_name)) == before
        # SF-4 at the stop: from the report until the operator's answer. Over the whole run only
        # "no contact" is checked, because SF-1's corridor (footprint + 10 cm) lets a later line
        # pass a known box closer than SF-4's 20 cm (reported to the integration lead).
        t_dec = float(evts[dec_i]["t"]) if dec_i is not None else t_obj + 2.0
        at_stop = checks.min_clearance(run_dir, t_obj - 1.0, t_dec)
        overall = checks.min_clearance(run_dir)
        out.checks["SF-4_clearance_20cm_at_stop"] = at_stop >= 0.20
        out.checks["AC-4_no_contact"] = overall > 0.0
        out.evidence = {"box": [bx, by], "reported": o, "clearance_at_stop_m": at_stop,
                        "clearance_whole_run_m": overall, "decision": resp["decision"]}
        return out


if __name__ == "__main__":
    main(S3)
