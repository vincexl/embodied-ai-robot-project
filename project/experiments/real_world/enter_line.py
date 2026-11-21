#!/usr/bin/env python3
"""Data entry for the real-world accuracy runs: one run folder per drawn line (NF-5).

Claude-written, 2026-11-20. Modelled on localization/scripts/set_tape.py: it
refuses to overwrite a measurement unless told to, recomputes every derived
number from the raw inputs, and never deletes anything.

  new      make the run folder for the next slot of data/run_order.csv
  rule     enter a steel-rule measurement of a drawn line
  photo    enter the points from extract_line_photo.py
  scrap    mark a run scrapped (kept, with the reason; the slot is repeated)
  trial    record the result of an object trial (AC-4)

Steel-rule measurement (section 4 ground truth):
  * end points: the distance in mm from each end of the ink to at least two
    reference marks (three is better: a least-squares fix). --start "R1=512.5,R2=1460" ...
  * straightness: lay the straightedge from the ink's start to its end and read the
    perpendicular gap from the edge to the ink center at equal stations, start and end
    included (normally 0 there), + = to the left of the start -> end direction:
    --offsets "0,0.4,0.9,1.1,0.6,0".

    python3 enter_line.py new --battery 12.3 --note "first slot"
    python3 enter_line.py rule --run <run folder> --line L2 --start "R1=432.0,R2=1534.5,R4=805.0" \
        --end "R1=1257.0,R2=734.0,R3=1022.5" --offsets "0,0.5,1.0,0.5,0" [--repeat 0] [--est-end 1.300,0.801]
    python3 enter_line.py photo --run <run folder> --csv <run>/measured/photo.csv
    python3 enter_line.py scrap --run <run folder> --reason "pen did not touch for the first 10 cm"
    python3 enter_line.py trial --run <run folder> --trial 3 --stopped 1 --contact 0 --clearance-cm 31 \
        --asked 1 --followed 1 --note "box seen at 0.55 m"
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from datetime import datetime, timezone

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
from scoring import lines as L, localization, runfolder as rf  # noqa: E402

DATA = os.path.join(HERE, "data")
REPO = os.path.dirname(PROJECT)
MEASURED_FIELDS = ["line_id", "segment", "repeat", "method", "measured_at", "points_m", "start_xy_m",
                   "end_xy_m", "straightness_mm", "straightness_rms_mm", "position_mm", "start_error_mm",
                   "end_error_mm", "heading_deg", "passed", "est_end_xy_m", "est_end_error_mm", "ac5_passed",
                   "raw_inputs", "note"]
SF4_CM = 20.0


# ---- geometry ------------------------------------------------------------------------------
def parse_dists(text: str) -> dict:
    out = {}
    for part in text.split(","):
        k, v = part.split("=")
        out[k.strip()] = float(v) / 1000.0
    return out


def trilaterate(dists: dict, marks: dict, guess) -> np.ndarray:
    """Point from distances (m) to >= 2 marks: Gauss-Newton least squares from a guess.

    With two marks there are two mirror solutions; starting at the planned point picks
    the one on the right side."""
    ids = [k for k in dists if k in marks]
    if len(ids) < 2:
        raise SystemExit(f"need distances to at least two reference marks, got {list(dists)}")
    p = np.asarray(guess, float).copy()
    c = np.array([marks[k] for k in ids])
    r = np.array([dists[k] for k in ids])
    for _ in range(50):
        diff = p - c
        rng = np.linalg.norm(diff, axis=1)
        J = diff / rng[:, None]
        step, *_ = np.linalg.lstsq(J, r - rng, rcond=None)
        p = p + step
        if np.linalg.norm(step) < 1e-9:
            break
    return p


def rule_points(start: np.ndarray, end: np.ndarray, offsets_mm: list[float]) -> np.ndarray:
    """Ink points from the straightedge chord and the perpendicular offsets at equal stations."""
    u = (end - start) / np.linalg.norm(end - start)
    n = np.array([-u[1], u[0]])
    f = np.linspace(0.0, 1.0, len(offsets_mm))
    off = np.asarray(offsets_mm, float) / 1000.0
    return start + f[:, None] * (end - start) + off[:, None] * n


# ---- run folders -------------------------------------------------------------------------------
def read_rows(path: str) -> list[dict]:
    return rf.read_csv_rows(path)


def write_rows(path: str, rows: list[dict]) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=MEASURED_FIELDS)
        w.writeheader()
        w.writerows(rows)


def store(run: str, line_id: str, segment: int, repeat: int, method: str, pts: np.ndarray,
          raw: dict, note: str, overwrite: bool, est_end=None) -> dict:
    mission = rf.read_mission(run)
    ln = next((x for x in mission["lines"] if x["id"] == line_id), None)
    if ln is None:
        raise SystemExit(f"line {line_id} is not in this run's mission")
    path = os.path.join(run, rf.MEASURED)
    rows = read_rows(path)
    same = [r for r in rows if r["line_id"] == line_id and int(r["segment"]) == segment and int(r["repeat"]) == repeat]
    if same and not overwrite:
        raise SystemExit(f"{line_id} segment {segment} repeat {repeat} is already entered; use --overwrite "
                         "to replace it, or --repeat N for another measurement of the same line.")
    rows = [r for r in rows if r not in same]
    sc = L.score_line({(line_id, segment): pts}, ln)["segments"][segment]
    a, b = L.drawn_end_points(pts, np.array(sc["planned_start"]), np.array(sc["planned_end"]))
    row = {"line_id": line_id, "segment": segment, "repeat": repeat, "method": method,
           "measured_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
           "points_m": json.dumps(np.round(pts, 5).tolist()), "start_xy_m": json.dumps(np.round(a, 5).tolist()),
           "end_xy_m": json.dumps(np.round(b, 5).tolist()),
           "straightness_mm": round(sc["straightness_max_mm"], 3), "straightness_rms_mm": round(sc["straightness_rms_mm"], 3),
           "position_mm": round(sc["position_error_mm"], 2), "start_error_mm": round(sc["start_error_mm"], 2),
           "end_error_mm": round(sc["end_error_mm"], 2), "heading_deg": round(sc["heading_error_deg"], 3),
           "passed": int(sc["line_passed"]), "est_end_xy_m": "", "est_end_error_mm": "", "ac5_passed": "",
           "raw_inputs": json.dumps(raw), "note": note}
    if est_end is not None:
        e = localization.endpoint_estimate_error(est_end, b)
        row.update(est_end_xy_m=json.dumps(list(est_end)), est_end_error_mm=round(e["error_m"] * 1000, 2),
                   ac5_passed=int(e["ac5_passed"]))
    rows.append(row)
    write_rows(path, rows)
    print(f"{line_id}: straightness {row['straightness_mm']} mm (RMS {row['straightness_rms_mm']}), position "
          f"{row['position_mm']} mm (start {row['start_error_mm']}, end {row['end_error_mm']}), heading "
          f"{row['heading_deg']} deg -> {'PASS' if row['passed'] else 'FAIL'}"
          + (f"; estimate end error {row['est_end_error_mm']} mm" if row["est_end_error_mm"] != "" else ""))
    return row


# ---- commands -----------------------------------------------------------------------------------
def cmd_new(args) -> None:
    meta = json.load(open(os.path.join(args.data, "randomization.json")))
    if args.trial:
        t = next(x for x in rf.read_csv_rows(os.path.join(args.data, "object_trials.csv")) if int(x["trial"]) == args.trial)
        run = rf.create_run("real", f"trial{args.trial:02d}_{t['kind']}_{t['line_id']}", os.path.join(REPO, meta["mission"]),
                            root=args.root, extra={"kind": "object_trial", "trial": args.trial, "line_id": t["line_id"],
                                                   "localization": "map", "battery_v": args.battery,
                                                   "randomization_seed": meta["seed"], "notes": args.note or ""})
        print(f"trial {args.trial}: put a {t['kind']} at ({t['x_m']}, {t['y_m']}) on {t['line_id']} "
              f"({float(t['fraction']):.0%} along it), then ask the agent to mark {t['line_id']}")
        print(f"run folder: {run}")
        return
    order = rf.read_csv_rows(os.path.join(args.data, "run_order.csv"))
    done = {}
    for run in rf.list_runs("real", args.root):
        info = rf.read_run_json(run)
        if info.get("kind") == "accuracy" and info.get("status") != "scrapped":
            done[int(info["slot"])] = run
    slot = args.slot or next((int(r["slot"]) for r in order if int(r["slot"]) not in done), None)
    if slot is None:
        raise SystemExit("every slot of run_order.csv has a run; nothing to do")
    if slot in done and not args.slot:
        raise SystemExit(f"slot {slot} already has {done[slot]}")
    r = next(x for x in order if int(x["slot"]) == slot)
    mission = os.path.join(REPO, meta["mission"])
    run = rf.create_run("real", f"slot{slot:02d}_{r['line_id']}_{r['localization']}", mission, root=args.root,
                        extra={"kind": "accuracy", "slot": slot, "line_id": r["line_id"],
                               "localization": r["localization"], "battery_v": args.battery,
                               "randomization_seed": meta["seed"], "notes": args.note or ""})
    # Both conditions steer on /odometry/global; "odom" starts the system with corrections:=off
    # (dock match, then wheel + IMU only; W8, 2026-11-21).
    how = ("map-based localizer: system.launch.py corrections:=on (default)" if r["localization"] == "map"
           else "wheel + IMU only: system.launch.py corrections:=off")
    print(f"slot {slot}: draw {r['line_id']} steering by {how}")
    print(f"run folder: {run}")


def estimate_end(args):
    """AC-5 estimate: --est-end x,y if given, else <run>/estimate/end_estimate.json (written by
    capture_end.py right after the line; added 2026-11-21), else None."""
    if args.est_end:
        return tuple(float(v) for v in args.est_end.split(","))
    path = os.path.join(args.run, "estimate", "end_estimate.json")
    if os.path.exists(path):
        with open(path) as fh:
            tip = json.load(fh)["pen_tip"]
        print(f"estimate end from {os.path.relpath(path, args.run)}: {tip[0]:.3f}, {tip[1]:.3f}")
        return float(tip[0]), float(tip[1])
    return None


def cmd_rule(args) -> None:
    marks = {m["id"]: (m["x"], m["y"]) for m in json.load(open(os.path.join(args.run, "reference_marks.json")))["marks"]}
    ln = next(x for x in rf.read_mission(args.run)["lines"] if x["id"] == args.line)
    seg = L.segments_of(ln)[args.segment]
    start = trilaterate(parse_dists(args.start), marks, seg[0])
    end = trilaterate(parse_dists(args.end), marks, seg[1])
    offsets = [float(v) for v in args.offsets.split(",")] if args.offsets else [0.0, 0.0]
    pts = rule_points(start, end, offsets)
    est = estimate_end(args)
    store(args.run, args.line, args.segment, args.repeat, "rule", pts,
          {"start": args.start, "end": args.end, "offsets_mm": args.offsets}, args.note or "", args.overwrite, est)
    rf.update_run_json(args.run, status="completed", ended=rf.read_run_json(args.run).get("ended")
                       or datetime.now(timezone.utc).isoformat())


def cmd_photo(args) -> None:
    rows = rf.read_csv_rows(args.csv)
    groups: dict = {}
    for r in rows:
        groups.setdefault((r["line_id"], int(r["segment"])), []).append([float(r["x_m"]), float(r["y_m"])])
    est = estimate_end(args)
    for (lid, seg), pts in groups.items():
        if args.line and lid != args.line:
            continue
        store(args.run, lid, seg, args.repeat, "photo", np.array(pts),
              {"csv": os.path.basename(args.csv)}, args.note or "", args.overwrite, est)
    rf.update_run_json(args.run, status="completed")


def cmd_scrap(args) -> None:
    info = rf.update_run_json(args.run, status="scrapped", scrap_reason=args.reason,
                              ended=datetime.now(timezone.utc).isoformat())
    print(f"{info['run_id']} scrapped: {args.reason}. Repeat the slot with: enter_line.py new --slot {info.get('slot')}")


def cmd_trial(args) -> None:
    trials = rf.read_csv_rows(os.path.join(args.data, "object_trials.csv"))
    t = next((x for x in trials if int(x["trial"]) == args.trial), None)
    if t is None:
        raise SystemExit(f"trial {args.trial} is not in object_trials.csv")
    path = os.path.join(args.run, "measured", "object_trial.json")
    if os.path.exists(path) and not args.overwrite:
        raise SystemExit(f"{path} exists; use --overwrite")
    ok = bool(args.stopped and not args.contact and args.clearance_cm >= SF4_CM and args.asked and args.followed)
    rec = {"trial": args.trial, "kind": t["kind"], "line_id": t["line_id"], "planned_xy_m": [float(t["x_m"]), float(t["y_m"])],
           "stopped": bool(args.stopped), "contact": bool(args.contact), "clearance_cm": args.clearance_cm,
           "asked_operator": bool(args.asked), "followed_answer": bool(args.followed), "success": ok,
           "note": args.note or "", "entered": datetime.now(timezone.utc).isoformat(timespec="seconds")}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    json.dump(rec, open(path, "w"), indent=2)
    rf.update_run_json(args.run, kind="object_trial", trial=args.trial, status="completed")
    print(f"trial {args.trial} ({t['kind']} on {t['line_id']}): {'SUCCESS' if ok else 'FAIL'}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=None, help="run-folder root (default RUN_ROOT)")
    ap.add_argument("--data", default=DATA)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("new")
    p.add_argument("--slot", type=int, default=None)
    p.add_argument("--trial", type=int, default=None, help="open an object-trial run instead")
    p.add_argument("--battery", type=float, default=None, help="V, read before the run")
    p.add_argument("--note", default="")
    for name in ("rule", "photo"):
        p = sub.add_parser(name)
        p.add_argument("--run", required=True)
        p.add_argument("--line", required=(name == "rule"))
        p.add_argument("--segment", type=int, default=0)
        p.add_argument("--repeat", type=int, default=0, help="0 = the measurement; 1.. = repeats (noise check)")
        p.add_argument("--est-end", default=None, help="x,y (m): the localizer's pen-tip end point (AC-5)")
        p.add_argument("--note", default="")
        p.add_argument("--overwrite", action="store_true")
        if name == "rule":
            p.add_argument("--start", required=True)
            p.add_argument("--end", required=True)
            p.add_argument("--offsets", default="")
        else:
            p.add_argument("--csv", required=True)
    p = sub.add_parser("scrap")
    p.add_argument("--run", required=True)
    p.add_argument("--reason", required=True)
    p = sub.add_parser("trial")
    p.add_argument("--run", required=True)
    p.add_argument("--trial", type=int, required=True)
    for k in ("stopped", "contact", "asked", "followed"):
        p.add_argument(f"--{k}", type=int, choices=[0, 1], required=True)
    p.add_argument("--clearance-cm", type=float, required=True)
    p.add_argument("--note", default="")
    p.add_argument("--overwrite", action="store_true")
    args = ap.parse_args()
    {"new": cmd_new, "rule": cmd_rule, "photo": cmd_photo, "scrap": cmd_scrap, "trial": cmd_trial}[args.cmd](args)


if __name__ == "__main__":
    main()
