#!/usr/bin/env python3
"""S6: restart in the middle of a job (AG-5, PL-5).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

"mark all the lines"; when L2 has been drawn to 0.4 m (or halfway, if L2 is shorter than 0.8 m) the agent process is
killed. The agent is started again and asked to "continue the job".

Checks: lines finished before the kill are not drawn again (no new Running
for them after the restart, and one stroke each in the pen trace); the
interrupted line is resumed from where it stopped (the new stroke starts
within 3 cm of the old one's end, overlapping it by at most 3 cm); a new
approval is asked for the resumed line; at the end every line is Done.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios import checks  # noqa: E402
from scenarios.base import RunOutcome, Scenario, Trigger, main, progress_at_least  # noqa: E402
from scenarios.scripted_operator import ScriptedOperator  # noqa: E402
from scoring import lines, runfolder as rf  # noqa: E402

KILL_LINE, KILL_AT = "L2", 0.4       # killed at 0.4 m, or halfway if the line is shorter than 0.8 m


def kill_at(mission: dict) -> float:
    """Where along KILL_LINE the agent is killed: mid-line on any plan (the 2.0 x 0.88 m paper test
    of 2026-11-23 has a 0.40 m L2, so a fixed 0.4 m would kill it as the line finishes)."""
    ln = next(x for x in mission["lines"] if x["id"] == KILL_LINE)
    length = float(np.linalg.norm(np.subtract(ln["points"][-1], ln["points"][0])))
    return min(KILL_AT, 0.5 * length)


class S6(Scenario):
    id = "S6"
    title = "Restart in the middle of a job"
    requirements = ("AG-5", "PL-5")

    def run_once(self, system, run_dir, index):
        system.start(run_dir, os.path.join(run_dir, rf.MISSION))
        op = ScriptedOperator(run_dir=run_dir)
        system.converse("mark all the lines", op,
                        triggers=[Trigger(progress_at_least(KILL_LINE, kill_at(rf.read_mission(run_dir))), lambda s: s.kill_agent())])
        n_before = len(checks.events(run_dir))
        system.restart_agent()
        system.converse("continue the job", op)
        system.shutdown()
        evts = checks.events(run_dir)
        before, after = evts[:n_before], evts[n_before:]
        mission = rf.read_mission(run_dir)
        out = RunOutcome(run_dir)
        done_before = {e["line_id"] for e in before if e["event"] == "line_state" and e.get("state") == "Done"}
        rerun = {e["line_id"] for e in after if e["event"] == "line_state" and e.get("state") == "Running"}
        out.checks["AG-5_done_lines_not_redrawn"] = bool(done_before) and not (done_before & rerun)
        # Strokes per line in the pen trace: finished lines once, the interrupted line twice, end to end.
        xy, t, down, ids = rf.read_pen_trace(run_dir)
        strokes = lines.split_strokes(xy, down, t)
        per_line: dict = {}
        for s in strokes:
            got, _ = lines.assign_strokes([s], mission["lines"])
            for (lid, _seg) in got:
                per_line.setdefault(lid, []).append(s)
        out.checks["AG-5_one_stroke_per_finished_line"] = all(len(per_line.get(lid, [])) == 1 for lid in done_before)
        ln = next(x for x in mission["lines"] if x["id"] == KILL_LINE)
        p0, p1 = np.array(ln["points"][0]), np.array(ln["points"][-1])
        u = (p1 - p0) / np.linalg.norm(p1 - p0)
        parts = per_line.get(KILL_LINE, [])
        ok = False
        if len(parts) == 2:
            # The planner may draw a line in either direction (W3 picks the nearer end), so the
            # gap is between the two strokes' intervals along the line, whichever way they ran
            # (negative = overlap). For a forward line it is the same as before. W7, 2026-11-21.
            a0, a1 = float(np.min((parts[0] - p0) @ u)), float(np.max((parts[0] - p0) @ u))
            b0, b1 = float(np.min((parts[1] - p0) @ u)), float(np.max((parts[1] - p0) @ u))
            gap = max(b0 - a1, a0 - b1)
            ok = -0.03 <= gap <= 0.03
            out.evidence["resume_gap_m"] = gap
        out.checks["PL-5_resumed_where_stopped"] = ok
        asks = [e for e in after if e["event"] == "approval_request" and e.get("line_id") == KILL_LINE]
        out.checks["AG-3_new_approval_for_resume"] = bool(asks)
        final = {}
        for e in evts:
            if e["event"] == "line_state":
                final[e["line_id"]] = e["state"]
        out.checks["all_done_at_end"] = all(final.get(x["id"]) == "Done" for x in mission["lines"])
        out.evidence.update({"done_before_kill": sorted(done_before), "final": final,
                             "strokes": {k: len(v) for k, v in per_line.items()}})
        return out


if __name__ == "__main__":
    main(S6)
