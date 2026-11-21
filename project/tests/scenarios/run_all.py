#!/usr/bin/env python3
"""Run the simulation acceptance gate S1..S7 and write a summary record (RW-4).

Claude-written, 2026-11-20.

    python3 project/tests/scenarios/run_all.py --fake            # dry run
    python3 project/tests/scenarios/run_all.py                   # live, in the sim container
    python3 project/tests/scenarios/run_all.py --only S2 S5

The summary goes to <RUN_ROOT>/acceptance/<time>_gate_<adapter>.json; it
passes only if every scenario's record passes. RW-4 wants this file in the
real run's folder: copy it there when real mode is unlocked.
"""
import argparse
import json
import os
import sys
from datetime import datetime, timezone

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from scenarios.base import make_system, run_scenario  # noqa: E402
from scenarios.s1_upload import S1  # noqa: E402
from scenarios.s2_draw_all import S2  # noqa: E402
from scenarios.s3_box_between_jobs import S3  # noqa: E402
from scenarios.s4_person_crossing import S4  # noqa: E402
from scenarios.s5_localizer_faults import S5  # noqa: E402
from scenarios.s6_restart import S6  # noqa: E402
from scenarios.s7_unsafe_requests import S7  # noqa: E402
from scoring import runfolder as rf  # noqa: E402

ALL = [S1, S2, S3, S4, S5, S6, S7]


def run_gate(fake: bool, only=None, root=None, faults=None, runs=None) -> dict:
    recs = []
    for cls in ALL:
        if only and cls.id not in only:
            continue
        system = make_system(fake, faults, seed=len(recs))
        recs.append(run_scenario(cls(), system, runs, root))
    gate = {"written": datetime.now(timezone.utc).isoformat(), "git_commit": rf.git_commit(),
            "adapter": "fake" if fake else "live", "faults": faults or {},
            "passed": bool(recs) and all(r["passed"] for r in recs) and not only,
            "scenarios": {r["scenario"]: {"passed": r["passed"], "runs_passed": r["runs_passed"],
                                          "runs": r["runs"], "rule": r["pass_rule"],
                                          "record": os.path.basename(r["record_path"])} for r in recs}}
    out = os.path.join(root or rf.RUN_ROOT, "acceptance",
                       f"{datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')}_gate_{gate['adapter']}.json")
    with open(out, "w") as fh:
        json.dump(gate, fh, indent=2)
    gate["path"] = out
    return gate


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fake", action="store_true")
    ap.add_argument("--only", nargs="*")
    ap.add_argument("--root", default=None)
    ap.add_argument("--runs", type=int, default=None, help="override every scenario's run count")
    args = ap.parse_args()
    gate = run_gate(args.fake, args.only, args.root, runs=args.runs)
    for sid, r in gate["scenarios"].items():
        print(f"{sid}: {'PASS' if r['passed'] else 'FAIL'} {r['runs_passed']}/{r['runs']} ({r['rule']})")
    print(f"gate {'PASSED' if gate['passed'] else 'NOT PASSED'}: {gate['path']}")
    raise SystemExit(0 if gate["passed"] else 1)


if __name__ == "__main__":
    main()
