#!/usr/bin/env python3
"""S5: lidar update dropped for 2 s, and a false update 50 cm off (LC-3, LC-4).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

During L1 (at 0.3 m) the lidar goes silent for 2 s. During L2 (at 0.3 m) one
localizer update 0.5 m off is injected.

Checks:
  LC-4  the silence is reported (localization_gap in the job log); the pen is
        up and the robot stopped no later than 1.3 s after the dropout began
        (1 s limit + 0.3 s to stop); outside the injected dropout no stretch
        over 1 s without an update while moving; the line is finished after.
  LC-3  the false update is rejected (updates.csv accepted = 0, and an
        update_rejected record); the estimate stays within 5 cm of truth for
        the 3 s after the injection.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios import checks  # noqa: E402
from scenarios.base import RunOutcome, Scenario, Trigger, main, progress_at_least  # noqa: E402
from scenarios.scripted_operator import ScriptedOperator  # noqa: E402
from scoring import localization, runfolder as rf  # noqa: E402

DROPOUT_S, FALSE_M = 2.0, 0.5


class S5(Scenario):
    id = "S5"
    title = "Lidar update dropped for 2 s, and a false update 50 cm off"
    requirements = ("LC-3", "LC-4")

    def run_once(self, system, run_dir, index):
        system.start(run_dir, os.path.join(run_dir, rf.MISSION))
        op = ScriptedOperator(run_dir=run_dir)
        trig = [Trigger(progress_at_least("L1", 0.3), lambda s: s.lidar_dropout(DROPOUT_S)),
                Trigger(progress_at_least("L2", 0.3), lambda s: s.false_update(FALSE_M))]
        system.converse("mark L1", op, triggers=trig[:1])
        system.converse("mark L2", op, triggers=trig[1:])
        system.shutdown()
        evts = checks.events(run_dir)
        gt = checks.gt_pose(run_dir)
        est = rf.read_csv_array(os.path.join(run_dir, rf.EST_POSE), ["t", "x", "y", "yaw"])
        upd = rf.read_csv_array(os.path.join(run_dir, rf.EST_UPDATES), ["t", "accepted", "dx", "dy", "dyaw"])
        out = RunOutcome(run_dir)
        # The dropout began at the trigger record (the L1 progress record at >= 0.3 m) plus the
        # adapter's injection latency (0 for the fake; a ros2 CLI call takes about a second).
        # Prefer the injection log's own time; else the trigger record plus the adapter's latency.
        lag = getattr(system, "inject_latency_s", 0.0)
        t_drop = checks.injection_time(run_dir, "lidar_dropout") or lag + next(float(e["t"]) for e in evts if e["event"] == "line_progress"
                            and e.get("line_id") == "L1" and float(e["progress_m"]) >= 0.3)
        gap_i = checks.first(evts, event="localization_gap")
        out.checks["LC-4_gap_reported"] = gap_i is not None
        out.checks["LC-4_stopped_in_1.3s"] = checks.speed_at(gt, t_drop + 1.3, t_drop + DROPOUT_S) < 0.005
        out.checks["LC-4_pen_up_in_1.3s"] = not checks.pen_down_between(run_dir, t_drop + 1.3, t_drop + DROPOUT_S)
        accepted = upd[upd[:, 1] == 1, 0]
        moving = [(a, b) for a, b in localization.moving_intervals(gt)]
        # Leave out the injected window (from the dropout to its end + the 1.3 s stop budget).
        trimmed = []
        for a, b in moving:
            if b <= t_drop or a >= t_drop + DROPOUT_S:
                trimmed.append((a, b))
            else:
                if a < t_drop:
                    trimmed.append((a, t_drop))
                if b > t_drop + DROPOUT_S:
                    trimmed.append((t_drop + DROPOUT_S, b))
        gaps = localization.update_gaps(accepted, trimmed)
        out.checks["LC-4_no_other_gaps"] = gaps["lc4_passed"]
        states = {}
        for e in evts:
            if e["event"] == "line_state":
                states[e["line_id"]] = e["state"]
        out.checks["LC-4_line_finished_after"] = states.get("L1") == "Done"
        t_false = checks.injection_time(run_dir, "false_update") or lag + next(float(e["t"]) for e in evts if e["event"] == "line_progress"
                             and e.get("line_id") == "L2" and float(e["progress_m"]) >= 0.3)
        near = upd[np.abs(upd[:, 0] - t_false) < 0.5 + lag]
        big = near[np.hypot(near[:, 2], near[:, 3]) > 0.4]
        out.checks["LC-3_false_update_rejected"] = big.size > 0 and bool(np.all(big[:, 1] == 0))
        out.checks["LC-3_rejection_logged"] = checks.first(evts, event="update_rejected") is not None
        err = localization.pose_errors(est, gt, [(t_false, t_false + 3.0)])
        out.checks["LC-3_estimate_within_5cm"] = err["n"] > 0 and err["max_m"] <= 0.05
        out.checks["L2_finished"] = states.get("L2") == "Done"
        out.evidence = {"t_dropout": t_drop, "gaps_outside": gaps, "t_false": t_false,
                        "estimate_after_false": err}
        return out


if __name__ == "__main__":
    main(S5)
