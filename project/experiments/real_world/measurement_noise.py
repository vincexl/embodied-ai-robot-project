#!/usr/bin/env python3
"""Measurement-noise check (section 4): the same drawn line measured five times.

Claude-written, 2026-11-20.

Enter the five measurements of one line in one run folder with
enter_line.py rule|photo --repeat 0..4 (take the rule off and lay it again,
or retake the photo, between repeats). This prints, per metric, the mean, the
standard deviation and the range of the five, and writes them to
data/measurement_noise.json. The report states the method's own error from
this; a metric whose noise is near its threshold cannot be judged by it.

    python3 measurement_noise.py --run <run folder> --line L1 [--method rule]
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from datetime import datetime, timezone

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
from scoring import lines as L, runfolder as rf  # noqa: E402

METRICS = ("straightness_mm", "position_mm", "start_error_mm", "end_error_mm", "heading_deg")
MIN_REPEATS = 5


def noise(rows: list[dict]) -> dict:
    out = {}
    for m in METRICS:
        v = np.array([float(r[m]) for r in rows])
        out[m] = {"mean": float(v.mean()), "sd": float(v.std(ddof=1)) if v.size > 1 else float("nan"),
                  "range": float(v.max() - v.min()), "values": v.tolist()}
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", required=True)
    ap.add_argument("--line", required=True)
    ap.add_argument("--method", default=None)
    ap.add_argument("--out", default=os.path.join(HERE, "data", "measurement_noise.json"))
    args = ap.parse_args()
    rows = [r for r in rf.read_csv_rows(os.path.join(args.run, rf.MEASURED))
            if r["line_id"] == args.line and (args.method is None or r["method"] == args.method)]
    if len(rows) < MIN_REPEATS:
        raise SystemExit(f"{len(rows)} measurements of {args.line}; the check needs {MIN_REPEATS}")
    res = noise(rows)
    print(f"{args.line}: {len(rows)} measurements ({', '.join(sorted({r['method'] for r in rows}))})")
    for m, s in res.items():
        thr = {"straightness_mm": L.PASS["straightness_mm"], "position_mm": L.PASS["position_mm"],
               "heading_deg": L.PASS["heading_deg"]}.get(m)
        print(f"  {m:16} mean {s['mean']:7.3f}  sd {s['sd']:6.3f}  range {s['range']:6.3f}"
              + (f"  (pass limit {thr})" if thr else ""))
    rec = {"run_id": rf.read_run_json(args.run)["run_id"], "line_id": args.line, "n": len(rows),
           "methods": sorted({r["method"] for r in rows}), "metrics": res,
           "written": datetime.now(timezone.utc).isoformat(timespec="seconds")}
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w") as fh:
        json.dump(rec, fh, indent=2)


if __name__ == "__main__":
    main()
