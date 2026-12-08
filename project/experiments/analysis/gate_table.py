#!/usr/bin/env python3
"""Simulation acceptance gate (report: Table "Simulation acceptance gate", Experiment B).

Reads a gate record from runs/acceptance/ (default: the passing gate of 2026-11-21,
20261121T195808Z_gate_live.json) and the scenario records it names, and prints:
  - runs passed per scenario against its pass rule;
  - for S2: the pass rate with its exact 95 % interval, the worst line over all runs
    (straightness, end-point error, heading) and the localization error against Gazebo's
    truth (the largest median and the largest 95th percentile over the runs).

    cd project/experiments/analysis && python3 gate_table.py [gate_record.json]

Claude-written, 2026-12-07.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from stats import clopper_pearson  # noqa: E402

ACC = os.path.join(HERE, "..", "runs", "acceptance")


def main():
    gate_name = sys.argv[1] if len(sys.argv) > 1 else "20261121T195808Z_gate_live.json"
    gate = json.load(open(os.path.join(ACC, os.path.basename(gate_name))))
    print(f"Gate {gate_name}: {'PASSED' if gate['passed'] else 'FAILED'}")
    for sid, s in sorted(gate["scenarios"].items()):
        print(f"  {sid}: {s['runs_passed']}/{s['runs']}  ({s['rule']})  {s['record']}")

    s2 = json.load(open(os.path.join(ACC, gate["scenarios"]["S2"]["record"])))
    lo, hi = clopper_pearson(s2["runs_passed"], s2["runs"])
    print(f"\nS2 pass rate {s2['runs_passed']}/{s2['runs']}, 95 % CI [{lo:.2f}, {hi:.2f}]")
    lines = [ln for run in s2["details"] for ln in run["evidence"]["lines"]]
    print(f"  worst of {len(lines)} lines: straightness {max(l['straightness_max_mm'] for l in lines):.2f} mm, "
          f"end point {max(l['position_error_mm'] for l in lines):.2f} mm, "
          f"heading {max(l['heading_error_deg'] for l in lines):.2f} deg")
    loc = [run["evidence"]["localization"] for run in s2["details"]]
    print(f"  localization vs truth, worst run of {len(loc)}: median {max(x['median_m'] for x in loc) * 1e3:.1f} mm, "
          f"95th percentile {max(x['p95_m'] for x in loc) * 1e3:.1f} mm")


if __name__ == "__main__":
    main()
