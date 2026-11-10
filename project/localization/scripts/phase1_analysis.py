#!/usr/bin/env python3
"""Phase 1 analysis: steering by the EKF with lidar vs without, runs 32-51 (pid_phase1).

Reads results/square_runs_clean.csv (run clean_square_runs.py first) and prints:
  RQ1 (primary)   tape return error, steered by /odometry/global vs /odometry/filtered.
                  Unpaired, exact one-sided permutation test on the difference of means
                  (H1: lidar steering returns closer), alpha 0.05. Hedges' g.
  RQ2 (secondary) end-point estimate error vs tape, lidar EKF vs no-lidar EKF, paired by run
                  (both filters run in every run). Exact two-sided sign-flip test, d_z.
  RQ3 (secondary) the same for wheel odometry vs no-lidar EKF.
  Holm correction across RQ2 and RQ3. 95 % CIs: percentile bootstrap, 20 000 resamples.
Also prints per-run rows and the coordinates for the paper's pgfplots figures.

    python3 phase1_analysis.py
"""
import csv
import itertools
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CLEAN = os.path.join(os.path.dirname(HERE), "results", "square_runs_clean.csv")
RNG = np.random.default_rng(1106)
B = 20000


def boot_ci(x, stat=np.mean):
    x = np.asarray(x, float)
    s = np.array([stat(RNG.choice(x, x.size)) for _ in range(B)])
    return np.percentile(s, [2.5, 97.5])


def boot_ci_diff(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    s = np.array([RNG.choice(a, a.size).mean() - RNG.choice(b, b.size).mean() for _ in range(B)])
    return np.percentile(s, [2.5, 97.5])


def exact_perm_one_sided(a, b):
    """P(mean(A*) - mean(B*) <= observed) over every split of the pooled runs."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    pool, na = np.concatenate([a, b]), a.size
    obs = a.mean() - b.mean()
    total, count = pool.sum(), 0
    n = 0
    for idx in itertools.combinations(range(pool.size), na):
        sa = pool[list(idx)].sum()
        diff = sa / na - (total - sa) / (pool.size - na)
        count += diff <= obs + 1e-12
        n += 1
    return count / n


def exact_signflip_two_sided(d):
    d = np.asarray(d, float)
    signs = np.array(list(itertools.product([1, -1], repeat=d.size)))
    means = (signs * d).mean(axis=1)
    return float(np.mean(np.abs(means) >= abs(d.mean()) - 1e-12))


def hedges_g(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    sp = math.sqrt(((a.size - 1) * a.var(ddof=1) + (b.size - 1) * b.var(ddof=1)) / (a.size + b.size - 2))
    j = 1 - 3 / (4 * (a.size + b.size) - 9)
    return (a.mean() - b.mean()) / sp * j


def holm(pvals):
    order = sorted(range(len(pvals)), key=lambda i: pvals[i])
    adj, running = [0.0] * len(pvals), 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (len(pvals) - rank) * pvals[i]))
        adj[i] = running
    return adj


def fmt(x, ci):
    return f"{x:5.2f} [{ci[0]:5.2f}, {ci[1]:5.2f}]"


def main():
    rows = [r for r in csv.DictReader(open(CLEAN)) if r["firmware"] == "pid_phase1"]
    rows.sort(key=lambda r: int(r["run"]))
    print(f"Phase 1 rows: {len(rows)} (runs {rows[0]['run']}-{rows[-1]['run']})")
    for r in rows:
        if r["flag"] or r["exclude_estimates"]:
            print(f"  note: run {r['run']} flag={r['flag']} exclude={r['exclude_estimates']}")

    g = [r for r in rows if r["steered_by"] == "/odometry/global"]
    f = [r for r in rows if r["steered_by"] == "/odometry/filtered"]
    rg = [float(r["tape_return_err_cm"]) for r in g]
    rf = [float(r["tape_return_err_cm"]) for r in f]

    print("\nRQ1 (primary): tape return error by steering estimate, cm, mean [95% CI]")
    print(f"  lidar EKF    n={len(rg)}  {fmt(np.mean(rg), boot_ci(rg))}  median {np.median(rg):.2f}  worst {max(rg):.2f}")
    print(f"  no-lidar EKF n={len(rf)}  {fmt(np.mean(rf), boot_ci(rf))}  median {np.median(rf):.2f}  worst {max(rf):.2f}")
    p1 = exact_perm_one_sided(rg, rf)
    print(f"  difference (lidar - no-lidar) {fmt(np.mean(rg) - np.mean(rf), boot_ci_diff(rg, rf))}")
    print(f"  exact one-sided permutation p = {p1:.3f}; Hedges g = {hedges_g(rg, rf):.2f}")
    for d in ("cw", "ccw"):
        a = [float(r["tape_return_err_cm"]) for r in g if r["direction"] == d]
        b = [float(r["tape_return_err_cm"]) for r in f if r["direction"] == d]
        print(f"  {d:3}: lidar {np.mean(a):.2f} (n={len(a)})  no-lidar {np.mean(b):.2f} (n={len(b)})")
    within = sum(x <= 5 for x in rg), sum(x <= 5 for x in rf)
    print(f"  runs ending within 5 cm: lidar {within[0]}/10, no-lidar {within[1]}/10")

    def errs(key, use):
        return np.array([float(r[f"{key}_err_cm"]) for r in use])

    print("\nEnd-point estimate error vs tape, all 20 runs, cm, mean [95% CI] / median")
    est = {}
    for key in ("lidar_ekf", "nolidar_ekf", "wheels", "slam"):
        e = errs(key, rows)
        est[key] = e
        print(f"  {key:12} {fmt(e.mean(), boot_ci(e))}  median {np.median(e):.2f}  worst {e.max():.2f}")

    d2 = est["lidar_ekf"] - est["nolidar_ekf"]
    d3 = est["wheels"] - est["nolidar_ekf"]
    p2, p3 = exact_signflip_two_sided(d2), exact_signflip_two_sided(d3)
    a2, a3 = holm([p2, p3])
    for name, d, p, a in (("RQ2 lidar - nolidar", d2, p2, a2), ("RQ3 wheels - nolidar", d3, p3, a3)):
        dz = d.mean() / d.std(ddof=1)
        print(f"  {name}: mean {fmt(d.mean(), boot_ci(d))}  median {np.median(d):.2f}  "
              f"d_z {dz:.2f}  p {p:.3f}  Holm {a:.3f}  lidar/wheels better in {int((d < 0).sum())}/20")
    keep = np.array([r["run"] != "49" for r in rows])
    d2k = d2[keep]
    print(f"  sensitivity, RQ2 without run 49 (slam mis-match): mean {d2k.mean():.2f}  "
          f"median {np.median(d2k):.2f}  p {exact_signflip_two_sided(d2k):.3f}")

    ups = np.array([float(r["slam_pose_updates"]) for r in rows])
    last = np.array([float(r["slam_last_update_s_before_end"]) for r in rows])
    std = np.array([float(r["slam_xy_std_cm"]) for r in rows])
    print(f"\nslam_toolbox per run: updates median {np.median(ups):.0f} (range {ups.min():.0f}-{ups.max():.0f}); "
          f"last update {np.median(last):.1f} s before the end (range {last.min():.1f}-{last.max():.1f}); "
          f"reported xy std {np.median(std):.2f} cm")
    bat = [float(r["battery_v"]) for r in rows]
    print(f"battery {min(bat):.2f}-{max(bat):.2f} V")

    print("\nPer run: run steer dir tape_err lidar_ekf_err nolidar_err wheels_err slam_err")
    for r in rows:
        print(f"  {r['run']} {r['steered_by'].split('/')[-1]:8} {r['direction']:3} {r['tape_return_err_cm']:>6} "
              f"{r['lidar_ekf_err_cm']:>6} {r['nolidar_ekf_err_cm']:>6} {r['wheels_err_cm']:>6} {r['slam_err_cm']:>6}")

    print("\npgfplots: tape end points (forward, left) per steering estimate")
    for name, use in (("global", g), ("filtered", f)):
        print(f"  {name}: " + " ".join(f"({float(r['tape_left_cm']):.2f},{float(r['tape_forward_cm']):.2f})" for r in use))

    print("\nPilot batches (all firmware labels), tape return error mean / n")
    allrows = list(csv.DictReader(open(CLEAN)))
    for fw in ("open_loop", "pid", "pid_checkB", "pid_slamtune", "pid_phase1"):
        use = [r for r in allrows if r["firmware"] == fw and r["tape_return_err_cm"] not in ("", None)
               and "tape" not in (r["exclude_estimates"] or "") and r["flag"] not in ("aborted", "not_driven", "scrapped")]
        if not use:
            continue
        t = [float(r["tape_return_err_cm"]) for r in use]
        le = [float(r["lidar_ekf_err_cm"]) for r in use if "lidar_ekf" not in r["exclude_estimates"].split(";")
              and r["lidar_ekf_err_cm"]]
        ne = [float(r["nolidar_ekf_err_cm"]) for r in use if "nolidar_ekf" not in r["exclude_estimates"].split(";")
              and r["nolidar_ekf_err_cm"]]
        print(f"  {fw:13} n={len(use):2} runs {use[0]['run']}-{use[-1]['run']}  return {np.mean(t):5.2f}  "
              f"lidar_ekf err {np.mean(le):5.2f} (n={len(le)})  nolidar err {np.mean(ne):5.2f} (n={len(ne)})")


if __name__ == "__main__":
    main()
