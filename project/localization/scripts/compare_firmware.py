#!/usr/bin/env python3
"""Compare square-test runs between two firmware versions (e.g. open_loop vs pid).

Reads results/square_runs_clean.csv (written by clean_square_runs.py) and prints, per firmware:
the true return error from the tape (how far the car ended from its start mark), and
how far each estimate was from the tape. The difference between the two firmware
versions is tested with a permutation test: shuffle the firmware labels many times;
the p-value is how often chance alone gives a difference at least as large.

    python3 compare_firmware.py                      # open_loop vs pid
    python3 compare_firmware.py --a open_loop --b pid --csv ../results/square_runs.csv
"""
import argparse
import csv
import math
import os
import random

HERE = os.path.dirname(os.path.abspath(__file__))


def mean(v):
    return sum(v) / len(v)


def sd(v):
    m = mean(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else float("nan")


def ci95(v, n_boot=20000, rng=random.Random(715)):
    means = sorted(mean([rng.choice(v) for _ in v]) for _ in range(n_boot))
    return means[int(0.025 * n_boot)], means[int(0.975 * n_boot)]


def permutation_p(a, b, n=50000, rng=random.Random(715)):
    observed = abs(mean(a) - mean(b))
    pooled = a + b
    hits = 0
    for _ in range(n):
        rng.shuffle(pooled)
        if abs(mean(pooled[:len(a)]) - mean(pooled[len(a):])) >= observed - 1e-12:
            hits += 1
    return (hits + 1) / (n + 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--a", default="open_loop")
    ap.add_argument("--b", default="pid")
    ap.add_argument("--csv", default=os.path.join(os.path.dirname(HERE), "results", "square_runs_clean.csv"),
                    help="the cleaned file from clean_square_runs.py (default)")
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.csv)))

    def values(fw, col, direction=None):
        # Estimates flagged in cleaning (exclude_estimates) drop out; the tape result always stays
        return [float(r[col]) for r in rows if r["firmware"] == fw and r[col] != ""
                and (direction is None or r["direction"] == direction)
                and col.replace("_err_cm", "") not in r.get("exclude_estimates", "").split(";")]

    print(f"{len(rows)} runs in {args.csv}\n")
    measures = [("tape_return_err_cm", "True return error (tape)"),
                ("lidar_ekf_err_cm", "EKF with lidar vs tape"),
                ("nolidar_ekf_err_cm", "EKF without lidar vs tape"),
                ("wheels_err_cm", "Wheels only vs tape")]
    for col, title in measures:
        print(title + " (cm)")
        print(f"  {'firmware':<12}{'runs':>5}{'mean':>8}{'95 % CI':>18}{'SD':>7}{'worst':>7}{'ccw':>7}{'cw':>7}")
        for fw in (args.a, args.b):
            v = values(fw, col)
            if not v:
                print(f"  {fw:<12}{0:>5}")
                continue
            lo, hi = ci95(v)
            ccw, cw = values(fw, col, "ccw"), values(fw, col, "cw")
            print(f"  {fw:<12}{len(v):>5}{mean(v):>8.2f}{lo:>9.2f} to {hi:<6.2f}{sd(v):>7.2f}{max(v):>7.2f}"
                  f"{(mean(ccw) if ccw else float('nan')):>7.2f}{(mean(cw) if cw else float('nan')):>7.2f}")
        a, b = values(args.a, col), values(args.b, col)
        if len(a) > 1 and len(b) > 1:
            pooled = math.sqrt(((len(a) - 1) * sd(a) ** 2 + (len(b) - 1) * sd(b) ** 2) / (len(a) + len(b) - 2))
            d = (mean(a) - mean(b)) / pooled if pooled > 0 else float("nan")
            print(f"  {args.a} - {args.b}: {mean(a) - mean(b):+.2f} cm, Cohen's d = {d:.2f}, "
                  f"permutation p = {permutation_p(a, b):.4f}")
        print()


if __name__ == "__main__":
    main()
