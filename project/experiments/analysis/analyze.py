#!/usr/bin/env python3
"""Real-world results for the report: tables, figures and the planned test (EV-1..EV-4).

Claude-written, 2026-11-20. Reads only the run folders (NF-5), through
real_world/collect_runs.py, and writes into output/ (or --out):

  summary.json             every number below, for the text of the report
  tables/line_accuracy.tex EV-1: per condition, straightness / position / heading:
                           n, mean [95 % bootstrap CI], median, worst; lines passing D1
  tables/d5_comparison.tex EV-2 (D5): position error, map-based localizer vs wheel + IMU only.
                           Exact one-sided permutation test (H1: map smaller), alpha 0.05,
                           Hedges' g, bootstrap CI of the difference of means
  tables/trials_agent.tex  AC-4 object-trial success with Clopper-Pearson 95 % interval;
                           EV-4 approvals per line, starts without a yes, object responses
                           in the job log, refusals
  figures/line_errors.pdf  per-line errors by condition with the D1 pass and target lines
  figures/d5_position.pdf  the D5 comparison
  failures.csv             EV-3: every flagged, scrapped or failing run, for the failure analysis

Rows flagged by collect_runs.py (scrapped, aborted, not measured, ...) are left
out of the statistics and listed in failures.csv. The test, its direction, alpha
and the effect size were fixed before the runs (decision D5).

    python3 analyze.py                     # real run folders under RUN_ROOT
    python3 analyze.py --root /tmp/synth   # e.g. after make_synthetic.py
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EXPERIMENTS = os.path.dirname(HERE)
PROJECT = os.path.dirname(EXPERIMENTS)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(EXPERIMENTS, "real_world"))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
import stats  # noqa: E402
from collect_runs import collect  # noqa: E402
from scoring import lines as L  # noqa: E402

ALPHA = 0.05
METRICS = [("straightness_mm", "Straightness (mm)", "straightness_mm"),
           ("position_mm", "Position (mm)", "position_mm"),
           ("heading_deg", "Heading (deg)", "heading_deg")]
CONDITIONS = {"map": "Map-based localizer", "odom": "Wheel + IMU only"}


def num(v) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def per_condition(lines: list[dict]) -> dict:
    out = {}
    for cond in CONDITIONS:
        rows = [r for r in lines if r["localization"] == cond]
        res = {"n_lines": len(rows), "n_passed": sum(int(num(r["passed"]) == 1) for r in rows)}
        res["pass_ci"] = stats.clopper_pearson(res["n_passed"], len(rows))
        for key, _, thr in METRICS:
            v = np.array([abs(num(r[key])) for r in rows])
            res[key] = stats.summary(v)
            res[key]["n_within_pass"] = int(np.sum(v <= L.PASS[thr] + L.EPS))
            res[key]["n_within_target"] = int(np.sum(v <= L.TARGET[thr] + L.EPS))
        est = np.array([num(r["est_end_error_mm"]) for r in rows])
        res["est_end_error_mm"] = stats.summary(est[np.isfinite(est)])
        res["ac5_passed"] = sum(int(num(r["ac5_passed"]) == 1) for r in rows)
        out[cond] = res
    return out


def d5(lines: list[dict]) -> dict:
    a = np.array([num(r["position_mm"]) for r in lines if r["localization"] == "map"])
    b = np.array([num(r["position_mm"]) for r in lines if r["localization"] == "odom"])
    if a.size < 2 or b.size < 2:
        return {"note": "fewer than two usable lines in a condition", "n_map": int(a.size), "n_odom": int(b.size)}
    p = stats.perm_test_one_sided(a, b)
    return {"metric": "position_mm", "h1": "map < odom", "alpha": ALPHA, "n_map": int(a.size), "n_odom": int(b.size),
            "mean_map": float(a.mean()), "mean_odom": float(b.mean()),
            "median_map": float(np.median(a)), "median_odom": float(np.median(b)),
            "diff_mean": float(a.mean() - b.mean()), "diff_ci": stats.boot_ci_diff(a, b),
            "p": p["p"], "p_method": p["method"], "significant": bool(p["p"] < ALPHA),
            "hedges_g": stats.hedges_g(a, b)}


def trials_and_agent(trials: list[dict], lines_all: list[dict]) -> dict:
    ok = [t for t in trials if not t["flag"]]
    k = sum(bool(t["success"]) and str(t["success"]).lower() not in ("false", "0") for t in ok)
    by_kind = {}
    for kind in ("box", "person"):
        tk = [t for t in ok if t["kind"] == kind]
        kk = sum(str(t["success"]).lower() in ("true", "1") for t in tk)
        by_kind[kind] = {"n": len(tk), "success": kk, "ci": stats.clopper_pearson(kk, len(tk))}
    runs = [r for r in lines_all + trials if not r["flag"]]
    apl = [num(r.get("approvals_per_line")) for r in lines_all if not r["flag"]]
    apl = [x for x in apl if np.isfinite(x)]
    no_yes = sum(int(num(r.get("starts_without_yes")) or 0) for r in runs if np.isfinite(num(r.get("starts_without_yes"))))
    obj_ev = sum(int(num(t.get("log_object_events"))) for t in ok if np.isfinite(num(t.get("log_object_events"))))
    obj_ok = sum(int(num(t.get("log_object_correct"))) for t in ok if np.isfinite(num(t.get("log_object_correct"))))
    ref = sum(int(num(r.get("refusals"))) for r in runs if np.isfinite(num(r.get("refusals"))))
    return {"trials": {"n": len(ok), "success": k, "rate": (k / len(ok)) if ok else math.nan,
                       "ci": stats.clopper_pearson(k, len(ok)), "by_kind": by_kind},
            "agent": {"approvals_per_line_mean": float(np.mean(apl)) if apl else math.nan,
                      "runs_with_log": len(apl), "starts_without_yes": no_yes,
                      "object_events_in_logs": obj_ev, "object_responses_correct": obj_ok,
                      "object_response_ci": stats.clopper_pearson(obj_ok, obj_ev), "refusals": ref}}


# ---- tables --------------------------------------------------------------------------------------
def f(x, d=2) -> str:
    return "--" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{d}f}"


def table_lines(pc: dict) -> str:
    rows = []
    for cond, label in CONDITIONS.items():
        r = pc[cond]
        for key, name, _ in METRICS:
            s = r[key]
            rows.append(f"{label} & {name} & {s['n']} & {f(s['mean'])} [{f(s['ci_low'])}, {f(s['ci_high'])}] & "
                        f"{f(s['median'])} & {f(s['worst'])} & {s['n_within_pass']}/{s['n']} \\\\")
        rows.append(r"\midrule")
    rows = rows[:-1]
    return ("\\begin{table}[t]\n\\centering\n\\caption{Line accuracy per drawn line, by localization. Mean with 95\\,\\% "
            "percentile bootstrap interval (20\\,000 resamples); worst is the largest error; the last column counts lines "
            "within the pass limit (straightness 3\\,mm, position 20\\,mm, heading 1.0$^\\circ$).}\n\\label{tab:line_accuracy}\n"
            "\\begin{tabular}{llrlrrr}\n\\toprule\nLocalization & Metric & $n$ & Mean [95\\,\\% CI] & Median & Worst & Pass \\\\\n"
            "\\midrule\n" + "\n".join(rows) + "\n\\bottomrule\n\\end{tabular}\n\\end{table}\n")


def table_d5(d: dict) -> str:
    if "p" not in d:
        return f"% D5 comparison not available: {d.get('note')}\n"
    return ("\\begin{table}[t]\n\\centering\n\\caption{Planned comparison (D5): end-point position error with the "
            "map-based localizer versus wheel and IMU only. Exact one-sided permutation test on the difference of means "
            f"($H_1$: map smaller, $\\alpha = {ALPHA}$); Hedges' $g$.}}\n\\label{{tab:d5}}\n"
            "\\begin{tabular}{lrrr}\n\\toprule\n & $n$ & Mean (mm) & Median (mm) \\\\\n\\midrule\n"
            f"Map-based localizer & {d['n_map']} & {f(d['mean_map'], 1)} & {f(d['median_map'], 1)} \\\\\n"
            f"Wheel + IMU only & {d['n_odom']} & {f(d['mean_odom'], 1)} & {f(d['median_odom'], 1)} \\\\\n\\midrule\n"
            f"\\multicolumn{{4}}{{l}}{{Difference {f(d['diff_mean'], 1)} mm [{f(d['diff_ci'][0], 1)}, {f(d['diff_ci'][1], 1)}], "
            f"$p = {d['p']:.3f}$ ({d['p_method']}), $g = {f(d['hedges_g'])}$}} \\\\\n"
            "\\bottomrule\n\\end{tabular}\n\\end{table}\n")


def table_trials(t: dict) -> str:
    tr, ag = t["trials"], t["agent"]
    rows = [f"Object trials, all & {tr['success']}/{tr['n']} & [{f(tr['ci'][0])}, {f(tr['ci'][1])}] \\\\"]
    for kind, v in tr["by_kind"].items():
        rows.append(f"\\quad {kind} & {v['success']}/{v['n']} & [{f(v['ci'][0])}, {f(v['ci'][1])}] \\\\")
    rows.append(f"Object responses correct (job log) & {ag['object_responses_correct']}/{ag['object_events_in_logs']} & "
                f"[{f(ag['object_response_ci'][0])}, {f(ag['object_response_ci'][1])}] \\\\")
    rows.append(f"Approvals asked per line (mean) & {f(ag['approvals_per_line_mean'])} & \\\\")
    rows.append(f"Lines started without a recorded yes & {ag['starts_without_yes']} & \\\\")
    rows.append(f"Refusals of unsafe requests & {ag['refusals']} & \\\\")
    return ("\\begin{table}[t]\n\\centering\n\\caption{Object trials (success: stopped without contact, kept 20\\,cm, asked "
            "the operator and followed the answer) with exact Clopper--Pearson 95\\,\\% intervals, and agent behaviour "
            "from the job logs.}\n\\label{tab:trials_agent}\n\\begin{tabular}{lrl}\n\\toprule\n & Count & 95\\,\\% CI \\\\\n"
            "\\midrule\n" + "\n".join(rows) + "\n\\bottomrule\n\\end{tabular}\n\\end{table}\n")


# ---- figures ------------------------------------------------------------------------------------
def figures(lines: list[dict], d: dict, out: str) -> list[str]:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed: figures skipped (see project/tests/DEPENDENCIES.md)")
        return []
    os.makedirs(out, exist_ok=True)
    made = []
    colors = {"map": "#1f5fa8", "odom": "#c2581b"}
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.6))
    g = np.random.default_rng(0)
    for ax, (key, name, thr) in zip(axes, METRICS):
        for i, cond in enumerate(CONDITIONS):
            v = np.array([abs(num(r[key])) for r in lines if r["localization"] == cond])
            ax.scatter(i + g.uniform(-0.08, 0.08, v.size), v, s=14, color=colors[cond], zorder=3)
            if v.size:
                ax.hlines(np.mean(v), i - 0.25, i + 0.25, color="black", lw=1.2, zorder=4)
        ax.axhline(L.PASS[thr], color="#555", ls="--", lw=0.8)
        ax.axhline(L.TARGET[thr], color="#999", ls=":", lw=0.8)
        ax.set_xticks(range(len(CONDITIONS)), ["map", "wheel+IMU"])
        ax.set_title(name, fontsize=9)
        ax.set_xlim(-0.6, 1.6)
        ax.set_ylim(bottom=0)
        ax.tick_params(labelsize=8)
    fig.tight_layout()
    p = os.path.join(out, "line_errors.pdf")
    fig.savefig(p)
    fig.savefig(p.replace(".pdf", ".png"), dpi=200)
    plt.close(fig)
    made.append(p)
    if "p" in d:
        fig, ax = plt.subplots(figsize=(3.4, 2.6))
        for i, cond in enumerate(CONDITIONS):
            v = np.array([num(r["position_mm"]) for r in lines if r["localization"] == cond])
            ax.scatter(i + g.uniform(-0.08, 0.08, v.size), v, s=16, color=colors[cond], zorder=3)
            lo, hi = stats.boot_ci(v)
            ax.errorbar(i + 0.25, v.mean(), yerr=[[v.mean() - lo], [hi - v.mean()]], fmt="o", color="black",
                        capsize=3, ms=4)
        ax.axhline(L.PASS["position_mm"], color="#555", ls="--", lw=0.8)
        ax.set_xticks(range(len(CONDITIONS)), ["map", "wheel+IMU"])
        ax.set_ylabel("End-point position error (mm)", fontsize=8)
        ax.set_title(f"p = {d['p']:.3f}, g = {d['hedges_g']:.2f}", fontsize=9)
        ax.set_ylim(bottom=0)
        ax.tick_params(labelsize=8)
        fig.tight_layout()
        p = os.path.join(out, "d5_position.pdf")
        fig.savefig(p)
        fig.savefig(p.replace(".pdf", ".png"), dpi=200)
        plt.close(fig)
        made.append(p)
    return made


def clean(o):
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, (np.floating, np.integer)):
        o = o.item()
    if isinstance(o, float) and not math.isfinite(o):
        return None
    return o


def analyze(root: str | None, out: str) -> dict:
    lines_all, trials = collect(root)
    usable = [r for r in lines_all if not r["flag"]]
    pc = per_condition(usable)
    comp = d5(usable)
    ta = trials_and_agent(trials, lines_all)
    os.makedirs(os.path.join(out, "tables"), exist_ok=True)
    for name, text in (("line_accuracy.tex", table_lines(pc)), ("d5_comparison.tex", table_d5(comp)),
                       ("trials_agent.tex", table_trials(ta))):
        with open(os.path.join(out, "tables", name), "w") as fh:
            fh.write(text)
    fails = [r for r in lines_all if r["flag"] or num(r["passed"]) != 1] + \
            [t for t in trials if t["flag"] or str(t["success"]).lower() not in ("true", "1")]
    with open(os.path.join(out, "failures.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["run_id", "what", "flag", "reason_or_numbers"])
        for r in fails:
            what = f"trial {r['trial']}" if "trial" in r else f"{r['line_id']} ({r['localization']})"
            detail = r.get("cleaning_log") or (f"straightness {r.get('straightness_mm')} mm, position {r.get('position_mm')} mm, "
                                                f"heading {r.get('heading_deg')} deg" if "trial" not in r else r.get("note", ""))
            w.writerow([r["run_id"], what, r["flag"] or "failed", detail])
    noise_path = os.path.join(EXPERIMENTS, "real_world", "data", "measurement_noise.json")
    summary = {"lines_total": len(lines_all), "lines_usable": len(usable), "per_condition": pc, "d5": comp,
               **ta, "failures": len(fails),
               "measurement_noise": json.load(open(noise_path)) if os.path.exists(noise_path) else None,
               "figures": figures(usable, comp, os.path.join(out, "figures"))}
    with open(os.path.join(out, "summary.json"), "w") as fh:
        json.dump(clean(summary), fh, indent=2)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=None, help="run-folder root (default RUN_ROOT)")
    ap.add_argument("--out", default=os.path.join(HERE, "output"))
    args = ap.parse_args()
    s = analyze(args.root, args.out)
    print(f"lines: {s['lines_usable']} usable of {s['lines_total']}")
    for cond, r in s["per_condition"].items():
        print(f"  {cond}: {r['n_passed']}/{r['n_lines']} lines pass D1; "
              + "; ".join(f"{k} mean {r[k]['mean']:.2f} [{r[k]['ci_low']:.2f}, {r[k]['ci_high']:.2f}] worst {r[k]['worst']:.2f}"
                          for k, _, _ in METRICS if r[k]["n"]))
    d = s["d5"]
    if "p" in d:
        print(f"D5 position: map {d['mean_map']:.1f} mm vs odom {d['mean_odom']:.1f} mm, diff {d['diff_mean']:.1f} "
              f"[{d['diff_ci'][0]:.1f}, {d['diff_ci'][1]:.1f}], p = {d['p']:.4f} ({d['p_method']}), g = {d['hedges_g']:.2f}")
    tr = s["trials"]
    print(f"object trials: {tr['success']}/{tr['n']} [{tr['ci'][0]:.2f}, {tr['ci'][1]:.2f}]")
    print(f"agent: {s['agent']}")
    print(f"failures listed: {s['failures']} -> {args.out}/failures.csv")


if __name__ == "__main__":
    main()
