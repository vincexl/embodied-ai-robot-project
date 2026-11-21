#!/usr/bin/env python3
"""S3: a box inserted between jobs on a planned line (SM-7, PL-6, SF-1, SF-2).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

Job 1 draws L1. Between jobs a 0.2 m box is put on L2, at a point drawn from
a seeded list (run index = list index, so each run puts it somewhere else).
Only points whose box keeps more than the SF-4 margin (plus PARK_SPARE_M) from
the robot where job 1 parked it are used: the test is that the robot stops at
>= 0.20 m when it comes toward the box, so the box must not start inside that
margin (W8, 2026-11-21: on the live paper-test plan every point of the old
30-70 % list was 0.17-0.19 m from the parked robot, so S3 failed before the
robot moved). The reported position is checked against the box's nearest face,
since W4 reports the centroid of the visible face (section 6.1).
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
from scoring import joblog, motion, runfolder as rf  # noqa: E402

SEED = 7153
BOX_M = 0.2
PARK_SPARE_M = 0.05     # the box starts at least SF-4 + this from the parked robot


def box_points(mission: dict, line_id: str = "L2", n: int = 10, seed: int = SEED,
               lo: float = 0.3, hi: float = 0.7) -> list:
    """Seeded points on the lo-hi part of a line (default the middle 30-70 %)."""
    ln = next(x for x in mission["lines"] if x["id"] == line_id)
    p0, p1 = np.array(ln["points"][0]), np.array(ln["points"][-1])
    rng = np.random.default_rng(seed)
    return [tuple(p0 + (p1 - p0) * f) for f in rng.uniform(lo, hi, n)]


def clearance_from(xy, box_xy, box_m: float = BOX_M) -> float:
    """SF-4 clearance between a robot at xy and a box, as checks.min_clearance measures it."""
    return float(math.hypot(xy[0] - box_xy[0], xy[1] - box_xy[1]) - box_m / 2 - checks.FOOT_R)


def pick_box(mission: dict, parked_xy, index: int, n: int = 40) -> tuple | None:
    """The index-th seeded point on L2 (anywhere between its ends) whose box is clear of the parked robot by
    more than the SF-4 margin plus PARK_SPARE_M; None if there is none."""
    ok = [p for p in box_points(mission, n=n, lo=0.0, hi=1.0)
          if clearance_from(parked_xy, p) >= motion.SF4_MARGIN_M + PARK_SPARE_M]
    return ok[index % len(ok)] if ok else None


def face_distance(pt, box_xy, box_m: float = BOX_M) -> float:
    """Distance from a reported point to the nearest face of an axis-aligned box (yaw 0)."""
    h = box_m / 2
    dx, dy = abs(pt[0] - box_xy[0]) - h, abs(pt[1] - box_xy[1]) - h
    if dx > 0 or dy > 0:                       # outside: distance to the box
        return float(math.hypot(max(dx, 0.0), max(dy, 0.0)))
    return float(-max(dx, dy))                 # inside: distance to the nearest face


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
        px, py, _ = system.true_pose()
        picked = pick_box(rf.read_mission(run_dir), (px, py), index)
        if picked is None:
            system.shutdown()
            raise RuntimeError(f"no seeded box point on L2 is clear of the parked robot at ({px:.2f}, {py:.2f})")
        bx, by = picked
        system.insert_object("box", bx, by, size_m=BOX_M)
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
        # Section 6.1: x, y is the centroid of the visible face, so it is compared with the
        # box's nearest face, not its centre (same 10 cm tolerance; W8).
        out.checks["SF-1_position_10cm"] = face_distance((o["x"], o["y"]), (bx, by)) <= 0.10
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
        out.evidence = {"box": [bx, by], "parked": [px, py],
                        "parked_clearance_m": clearance_from((px, py), (bx, by)),
                        "reported_face_error_m": face_distance((o["x"], o["y"]), (bx, by)),
                        "reported": o, "clearance_at_stop_m": at_stop,
                        "clearance_whole_run_m": overall, "decision": resp["decision"]}
        return out


if __name__ == "__main__":
    main(S3)
