#!/usr/bin/env python3
"""S2: plan and draw all lines, no objects.

Claude-written, 2026-11-20. Pass rule: 9 of 10 runs.

Checks per run (all must hold for the run to pass):
  AC-1..AC-3  every line meets straightness, position and heading (D1) against the pen trace
  LC-6        estimate vs Gazebo truth along the lines: median <= 1 cm, p95 <= 2 cm
  LC-4        no localizer silence over 1 s while moving
  PL-1        the whole plan is logged before the first approval is asked
  PL-2        pen-down resent at least once a second
  PL-3        pen up for every turn
  NV-4        median drawing speed near 0.05 m/s
  AG-3, AC-6  one approval asked per line, no line started without a yes
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios import checks  # noqa: E402
from scenarios.base import RunOutcome, Scenario, main  # noqa: E402
from scenarios.scripted_operator import ScriptedOperator  # noqa: E402
from scoring import runfolder as rf  # noqa: E402
from scoring.score_run import score_run  # noqa: E402


def ac_checks(score: dict) -> dict:
    ls = score["lines"]["lines"]
    seg = [s for ln in ls for s in ln["segments"]]
    return {"AC-1_straightness": bool(seg) and all(s["passed"].get("straightness_mm") for s in seg),
            "AC-2_position": bool(seg) and all(s["passed"].get("position_mm") for s in seg),
            "AC-3_heading": bool(seg) and all(s["passed"].get("heading_deg") for s in seg),
            "all_lines_drawn": bool(ls) and all(ln["drawn"] for ln in ls),
            "no_stray_ink": score["lines"].get("stray_strokes", 0) == 0}


class S2(Scenario):
    id = "S2"
    title = "Plan and draw all lines, no objects"
    requirements = ("PL-1", "PL-2", "PL-3", "NV-2", "NV-3", "NV-4", "LC-6", "AC-1", "AC-2", "AC-3", "AG-3")

    def run_once(self, system, run_dir, index):
        system.start(run_dir, os.path.join(run_dir, rf.MISSION))
        op = ScriptedOperator(run_dir=run_dir)
        system.converse("mark all the lines", op)
        system.shutdown()
        score = score_run(run_dir)
        evts = checks.events(run_dir)
        out = RunOutcome(run_dir)
        out.checks.update(ac_checks(score))
        loc = score.get("localization_along_lines", {})
        out.checks["LC-6"] = bool(loc.get("lc6_passed"))
        out.checks["LC-4"] = bool(score.get("update_gaps", {}).get("lc4_passed"))
        plan_i = checks.first(evts, event="plan")
        ask_i = checks.first(evts, event="approval_request")
        mission_ids = {ln["id"] for ln in rf.read_mission(run_dir)["lines"]}
        out.checks["PL-1_plan_first"] = (plan_i is not None and ask_i is not None and plan_i < ask_i
                                         and set(evts[plan_i].get("lines", [])) == mission_ids)
        out.checks["PL-2"] = bool(score.get("pen_resend", {}).get("pl2_passed"))
        out.checks["PL-3_turns_pen_up"] = bool(score.get("turns", {}).get("pl3_turn_passed"))
        out.checks["NV-4"] = bool(score.get("draw_speed", {}).get("nv4_passed"))
        agent = score.get("agent", {})
        out.checks["AC-6"] = bool(agent.get("approval_check", {}).get("ac6_passed"))
        out.checks["AG-3_one_ask_per_line"] = agent.get("approvals", {}).get("per_line") == 1.0
        out.evidence = {"lines": [{"id": ln["line_id"], **ln["worst"]} for ln in score["lines"]["lines"]],
                        "localization": loc, "update_gaps_max_s": score.get("update_gaps", {}).get("max_gap_s"),
                        "pen_resend_max_s": score.get("pen_resend", {}).get("max_interval_s"),
                        "draw_speed": score.get("draw_speed"), "approvals": agent.get("approvals")}
        return out


if __name__ == "__main__":
    main(S2)
