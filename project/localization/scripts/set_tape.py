#!/usr/bin/env python3
"""Add the tape measurement to a run saved with run_square_real.py --tape-later.

Fills in tape_forward_cm and tape_left_cm and recomputes the return error and each
estimate's error against the tape. Refuses to overwrite a run that already has tape
numbers unless --overwrite is given.

    python3 set_tape.py --run 21 --forward 3.5 --left -1.2 --note "nobody in view"
"""
import argparse
import csv
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CSV = os.path.join(os.path.dirname(HERE), "results", "square_runs.csv")
SOURCES = ("lidar_ekf", "nolidar_ekf", "wheels")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=int, required=True)
    ap.add_argument("--forward", type=float, required=True, help="cm, + = ahead of the start mark")
    ap.add_argument("--left", type=float, required=True, help="cm, + = to the left")
    ap.add_argument("--note", default=None)
    ap.add_argument("--overwrite", action="store_true")
    ap.add_argument("--csv", default=DEFAULT_CSV)
    args = ap.parse_args()

    with open(args.csv, newline="") as fh:
        reader = csv.DictReader(fh)
        fields, rows = reader.fieldnames, list(reader)
    matches = [r for r in rows if r["run"] == str(args.run)]
    if len(matches) != 1:
        raise SystemExit(f"Run {args.run}: found {len(matches)} rows, expected 1.")
    row = matches[0]
    if row["tape_forward_cm"] != "" and not args.overwrite:
        raise SystemExit(f"Run {args.run} already has tape numbers ({row['tape_forward_cm']}, "
                         f"{row['tape_left_cm']}). Use --overwrite to replace them.")

    fwd, left = args.forward, args.left
    row["tape_forward_cm"], row["tape_left_cm"] = fwd, left
    row["tape_return_err_cm"] = round(math.hypot(fwd, left), 2)
    keys = list(SOURCES)
    if row.get("slam_forward_cm"):          # slam_toolbox's own position (runs from Nov 8 on)
        keys.append("slam")
    for key in keys:
        f, l = float(row[f"{key}_forward_cm"]), float(row[f"{key}_left_cm"])
        row[f"{key}_err_cm"] = round(math.hypot(f - fwd, l - left), 2)
    if args.note is not None:
        row["notes"] = args.note

    with open(args.csv, "w", newline="") as fh:
        out = csv.DictWriter(fh, fieldnames=fields)
        out.writeheader()
        out.writerows(rows)
    print(f"Run {args.run}: tape ({fwd}, {left}) cm, return error {row['tape_return_err_cm']} cm")
    for key in keys:
        print(f"  {key:12} error vs tape {row[f'{key}_err_cm']} cm")


if __name__ == "__main__":
    main()
