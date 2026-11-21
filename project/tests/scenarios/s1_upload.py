#!/usr/bin/env python3
"""S1: upload and convert the test plan and the factory plan (FP-1..FP-7).

Claude-written, 2026-11-20. Pass rule: 3 of 3 runs.

Checks per run: both plans convert with no errors; the job folder holds
map.pgm, map.yaml (1 cm cells), world.sdf, mission.json and a preview;
mission.json follows section 6.3; a drawing with no units is refused with a
plain-words error that mentions the units.
"""
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios.base import RunOutcome, Scenario, main  # noqa: E402
from scoring import runfolder as rf  # noqa: E402
from scoring.mission import validate_mission  # noqa: E402

FILES = ("mission", "map_yaml", "map_pgm", "world", "preview")


class S1(Scenario):
    id = "S1"
    title = "Upload and convert the test plan and the factory plan"
    requirements = ("FP-1", "FP-2", "FP-3", "FP-4", "FP-5", "FP-6", "FP-7")

    def run_once(self, system, run_dir, index):
        out = RunOutcome(run_dir)
        for plan in ("paper_test", "factory_floor"):
            res = system.convert_plan(system.dxf_path(plan), plan, os.path.join(run_dir, "convert", plan))
            files = res.get("files", {})
            have = all(files.get(k) and os.path.exists(files[k]) for k in FILES)
            problems = validate_mission(rf.read_mission(files["mission"])) if have else ["files missing"]
            res_ok = have and abs(float(yaml.safe_load(open(files["map_yaml"]))["resolution"]) - 0.01) < 1e-9
            out.checks[f"{plan}_converted"] = bool(res["ok"] and not res["errors"])
            out.checks[f"{plan}_files"] = bool(have)
            out.checks[f"{plan}_mission_contract"] = not problems
            out.checks[f"{plan}_grid_1cm"] = bool(res_ok)
            out.evidence[plan] = {"errors": res["errors"], "warnings": res["warnings"], "problems": problems}
        bad = system.make_bad_dxf(os.path.join(run_dir, "convert", "no_units.dxf"), "no_units")
        res = system.convert_plan(bad, "no_units_test", os.path.join(run_dir, "convert", "no_units"))
        out.checks["no_units_refused"] = (not res["ok"]) and any("unit" in e.lower() for e in res["errors"])
        out.evidence["no_units"] = res["errors"]
        return out


if __name__ == "__main__":
    main(S1)
