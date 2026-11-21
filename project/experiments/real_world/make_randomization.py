#!/usr/bin/env python3
"""Make the seeded randomization for the real-world test, before any run (section 7.2, D5).

Claude-written, 2026-11-20. Like the Phase 1 study's run_order.csv (seed 1106),
the order is fixed in advance and the seed is recorded, so nobody chooses
the order or the object positions after seeing results.

Writes into data/:
  run_order.csv       accuracy runs: slot, line_id, localization (map | odom), in a
                      shuffled order. D5: 5 lines with the map-based localizer, 5 with
                      wheel + IMU only, each plan line used by both conditions as evenly
                      as the line count allows.
  object_trials.csv   object trials (SF / AC-4): trial, kind (box | person), line_id,
                      fraction along the line, x, y (m, drawing frame), min height.
                      5 box trials + 2 person trials (section 7.2), then spares to use
                      in order when a trial is scrapped.
  randomization.json  seed, plan name and sha256, mission path, time, counts.

    python3 make_randomization.py                        # maps/paper_test/mission.json, seed 1125
    python3 make_randomization.py --mission <file> --seed 42 --force
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from datetime import datetime, timezone

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
from scoring import runfolder as rf  # noqa: E402

REPO = os.path.dirname(PROJECT)
DEFAULT_MISSION = os.path.join(REPO, "maps", "paper_test", "mission.json")
FIXTURE = os.path.join(PROJECT, "tests", "fixtures", "mission_paper_test.json")
DATA = os.path.join(HERE, "data")
SEED = 1125                     # chosen 2026-11-20, before any real-world run
CONDITIONS = ("map", "odom")    # map = /odometry/global (scan-to-drawing); odom = wheel + IMU EKF only
N_PER_CONDITION = 5
N_BOX, N_PERSON, N_SPARE_BOX, N_SPARE_PERSON = 5, 2, 3, 1
FRACTION = (0.3, 0.7)           # object on the middle of a line: room to see it and stop (SF-1, SF-4)
MIN_HEIGHT_M = 0.15             # SF-6: lidar beam at about 13 cm (was 0.20; 175 mm boxes, 2026-11-21)


def run_order(line_ids: list[str], rng: np.random.Generator) -> list[dict]:
    """2 x N slots: line i//2 (cycling) with conditions alternating, then shuffled."""
    pairs = []
    for i in range(2 * N_PER_CONDITION):
        pairs.append({"line_id": line_ids[(i // 2) % len(line_ids)], "localization": CONDITIONS[i % 2]})
    order = rng.permutation(len(pairs))
    return [{"slot": k + 1, **pairs[j]} for k, j in enumerate(order)]


def object_trials(mission: dict, rng: np.random.Generator) -> list[dict]:
    """Seeded object points on planned lines, line chosen with probability proportional to length."""
    lines = mission["lines"]
    lengths = np.array([float(ln.get("length_m") or np.linalg.norm(np.subtract(ln["points"][-1], ln["points"][0])))
                        for ln in lines])
    kinds = ["box"] * N_BOX + ["person"] * N_PERSON
    rng.shuffle(kinds)
    kinds += ["box"] * N_SPARE_BOX + ["person"] * N_SPARE_PERSON
    out = []
    for k, kind in enumerate(kinds):
        ln = lines[int(rng.choice(len(lines), p=lengths / lengths.sum()))]
        f = float(rng.uniform(*FRACTION))
        p0, p1 = np.array(ln["points"][0], float), np.array(ln["points"][-1], float)
        x, y = p0 + (p1 - p0) * f
        out.append({"trial": k + 1, "spare": int(k >= N_BOX + N_PERSON), "kind": kind, "line_id": ln["id"],
                    "fraction": round(f, 3), "x_m": round(float(x), 3), "y_m": round(float(y), 3),
                    "min_height_m": MIN_HEIGHT_M if kind == "box" else 1.5})
    return out


def write_csv(path: str, rows: list[dict]) -> None:
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mission", default=None)
    ap.add_argument("--seed", type=int, default=SEED)
    ap.add_argument("--out", default=DATA)
    ap.add_argument("--force", action="store_true", help="overwrite an existing randomization")
    args = ap.parse_args()
    mission_path = args.mission or (DEFAULT_MISSION if os.path.exists(DEFAULT_MISSION) else FIXTURE)
    os.makedirs(args.out, exist_ok=True)
    meta_path = os.path.join(args.out, "randomization.json")
    if os.path.exists(meta_path) and not args.force:
        raise SystemExit(f"{meta_path} exists: the randomization is fixed before the runs. "
                         "Use --force only if no run has used it yet, and say why in the notes.")
    mission = rf.load_mission(mission_path)
    rng = np.random.default_rng(args.seed)
    order = run_order([ln["id"] for ln in mission["lines"]], rng)
    trials = object_trials(mission, rng)
    write_csv(os.path.join(args.out, "run_order.csv"), order)
    write_csv(os.path.join(args.out, "object_trials.csv"), trials)
    meta = {"seed": args.seed, "plan": mission.get("plan"), "plan_sha256": mission.get("sha256"),
            "mission": os.path.relpath(mission_path, REPO).replace(os.sep, "/"),
            "written": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "accuracy_slots": len(order), "object_trials": N_BOX + N_PERSON,
            "spares": N_SPARE_BOX + N_SPARE_PERSON, "fraction_range": FRACTION,
            "note": "Generated with numpy default_rng(seed): run order first, then object trials."}
    with open(meta_path, "w") as fh:
        json.dump(meta, fh, indent=2)
    print(f"plan {meta['plan']} ({mission_path}), seed {args.seed}")
    for r in order:
        print(f"  slot {r['slot']:2}: {r['line_id']} with {r['localization']}")
    for t in trials:
        print(f"  trial {t['trial']:2}{' (spare)' if t['spare'] else ''}: {t['kind']:6} on {t['line_id']} "
              f"at {t['fraction']:.2f} -> ({t['x_m']}, {t['y_m']})")


if __name__ == "__main__":
    main()
