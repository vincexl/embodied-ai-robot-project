#!/usr/bin/env python3
"""Collect the real-world run folders into the tables the analysis reads (NF-5).

Claude-written, 2026-11-20. Modelled on localization/scripts/clean_square_runs.py:
the run folders (the raw data) are never changed; every correction and flag
is listed below with its reason, so the cleaning can be reviewed and rerun.
Rows are never deleted: a scrapped, aborted or flagged run stays in the
table with its flag, and the analysis decides what to leave out.

Writes data/lines_real.csv (one row per drawn line, the repeat-0 measurement)
and data/trials_real.csv (one row per object trial).

    python3 collect_runs.py [--root <RUN_ROOT>] [--out data]
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
from scoring import joblog, runfolder as rf  # noqa: E402

# ---- Corrections: run_id -> ({column: new value}, reason). Example:
#   "20261127T150000Z_real_slot03_L2_map": ({"straightness_mm": 1.4}, "entered 14 for 1.4; see the photo")
CORRECTIONS: dict = {}

# ---- Flags: run_id -> (flag, reason). A flagged run is left out of the accuracy analysis.
# Flags used: scrapped (set by enter_line.py scrap, read from run.json), aborted, protocol_deviation.
FLAGS: dict = {}

LINE_FIELDS = ["run_id", "slot", "line_id", "localization", "status", "flag", "exclude", "battery_v", "method",
               "straightness_mm", "straightness_rms_mm", "position_mm", "start_error_mm", "end_error_mm",
               "heading_deg", "passed", "est_end_error_mm", "ac5_passed", "n_repeats", "approvals_per_line",
               "starts_without_yes", "refusals", "scrap_reason", "cleaning_log"]
TRIAL_FIELDS = ["run_id", "trial", "kind", "line_id", "status", "flag", "exclude", "stopped", "contact",
                "clearance_cm", "asked_operator", "followed_answer", "success", "log_object_events",
                "log_object_correct", "starts_without_yes", "refusals", "note", "cleaning_log"]


def agent_numbers(run: str) -> dict:
    ev = joblog.read_job_log(os.path.join(run, rf.JOB_LOG))
    if not ev:
        return {"approvals_per_line": "", "starts_without_yes": "", "refusals": "",
                "log_object_events": "", "log_object_correct": ""}
    m = joblog.behaviour_metrics(ev)
    return {"approvals_per_line": m["approvals"]["per_line"],
            "starts_without_yes": len(m["approval_check"]["starts_without_yes"]),
            "refusals": m["refusals"], "log_object_events": m["object_events"],
            "log_object_correct": m["object_correct"]}


def flag_of(info: dict) -> tuple[str, str]:
    if info["run_id"] in FLAGS:
        return FLAGS[info["run_id"]]
    if info.get("status") == "scrapped":
        return "scrapped", info.get("scrap_reason", "")
    if info.get("status") in ("aborted", "invalid", "running"):
        return info["status"], info.get("notes", "")
    return "", ""


def collect(root: str | None = None) -> tuple[list[dict], list[dict]]:
    lines, trials = [], []
    for run in rf.list_runs("real", root):
        info = rf.read_run_json(run)
        flag, why = flag_of(info)
        log = [why] if why else []
        agent = agent_numbers(run)
        if info.get("kind") == "object_trial":
            path = os.path.join(run, "measured", "object_trial.json")
            t = json.load(open(path)) if os.path.exists(path) else {}
            if not t and not flag:
                flag, log = "no_result", ["no object_trial.json entered"]
            row = {"run_id": info["run_id"], "trial": info.get("trial"), "kind": t.get("kind", ""),
                   "line_id": info.get("line_id"), "status": info.get("status"), "flag": flag,
                   "exclude": int(bool(flag)), "stopped": t.get("stopped", ""), "contact": t.get("contact", ""),
                   "clearance_cm": t.get("clearance_cm", ""), "asked_operator": t.get("asked_operator", ""),
                   "followed_answer": t.get("followed_answer", ""), "success": t.get("success", ""),
                   "note": t.get("note", ""), **{k: agent[k] for k in ("log_object_events", "log_object_correct", "starts_without_yes", "refusals")}}
            row["cleaning_log"] = " | ".join(log)
            trials.append(row)
            continue
        meas = [r for r in rf.read_csv_rows(os.path.join(run, rf.MEASURED)) if r["line_id"] == info.get("line_id")]
        first = next((r for r in meas if int(r["repeat"]) == 0), None)
        if first is None and not flag:
            flag, log = "not_measured", ["no repeat-0 measurement entered"]
        row = {"run_id": info["run_id"], "slot": info.get("slot"), "line_id": info.get("line_id"),
               "localization": info.get("localization"), "status": info.get("status"), "flag": flag,
               "exclude": int(bool(flag)), "battery_v": info.get("battery_v"), "n_repeats": len(meas),
               "scrap_reason": info.get("scrap_reason", ""),
               **{k: agent[k] for k in ("approvals_per_line", "starts_without_yes", "refusals")}}
        for k in ("method", "straightness_mm", "straightness_rms_mm", "position_mm", "start_error_mm",
                  "end_error_mm", "heading_deg", "passed", "est_end_error_mm", "ac5_passed"):
            row[k] = first[k] if first else ""
        if info["run_id"] in CORRECTIONS:
            changes, reason = CORRECTIONS[info["run_id"]]
            for col, val in changes.items():
                log.append(f"{col}: {row[col]!r} -> {val!r}")
                row[col] = val
            log.append(reason)
        row["cleaning_log"] = " | ".join(log)
        lines.append(row)
    return lines, trials


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=None)
    ap.add_argument("--out", default=os.path.join(HERE, "data"))
    args = ap.parse_args()
    lines, trials = collect(args.root)
    os.makedirs(args.out, exist_ok=True)
    for name, fields, rows in (("lines_real.csv", LINE_FIELDS, lines), ("trials_real.csv", TRIAL_FIELDS, trials)):
        with open(os.path.join(args.out, name), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields)
            w.writeheader()
            w.writerows(rows)
    print(f"{len(lines)} line runs ({sum(not r['flag'] for r in lines)} usable), "
          f"{len(trials)} object trials ({sum(not r['flag'] for r in trials)} usable) -> {args.out}")
    for r in lines + trials:
        if r["flag"]:
            print(f"  {r['run_id']}: {r['flag']} {r['cleaning_log']}")


if __name__ == "__main__":
    main()
