#!/usr/bin/env python3
"""After an object trial: read the job log, fill in what the system recorded, enter the trial.

Claude-written, 2026-11-21. No ROS needed. From <run>/job_log.jsonl it derives three of the
five AC-4 checks, the operator gives the two that only a person can see (contact, measured
clearance), and it calls `enter_line.py trial` with all five:

    stopped   the agent logged an unexpected object on the requested line (it does so only
              after the executor has stopped and lifted the pen)
    asked     an operator answer to an "Unexpected object ..." question was logged
    followed  what happened after the answer matches it:
                skip -> the line ended Skipped; abort -> the line was not drawn on after;
                plan -> a new plan was made; wait -> the line went on (Running/Done) or the
                question was asked again
The lidar's distance to the object at detection is shown as a hint, never as the clearance.

    python3 trial_report.py --run $RUN --trial 4            # asks for contact and clearance
    python3 trial_report.py --run $RUN --trial 4 --contact 0 --clearance-cm 27
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import session_log  # noqa: E402

OBJECT_PROMPT = "unexpected object"


def read_jsonl(path: str) -> list[dict]:
    with open(path, encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


def derive(records: list[dict], line_id: str | None = None) -> dict:
    """The system's side of an object trial, from the job log records (in file order)."""
    objs = [(i, r) for i, r in enumerate(records) if r.get("kind") == "object"
            and (line_id is None or r.get("line_id") == line_id)]
    out = {"stopped": 0, "asked": 0, "followed": 0, "decision": None, "line_id": line_id,
           "detected_distance_m": None, "moving": None, "why": []}
    if not objs:
        out["why"].append("no object event in the job log: the robot did not stop for it")
        return out
    i, obj = objs[0]
    line = obj.get("line_id") or line_id
    out.update(stopped=1, decision=obj.get("decision"), line_id=line,
               detected_distance_m=(obj.get("object") or {}).get("distance_m"),
               moving=(obj.get("object") or {}).get("moving"))
    answers = [r for r in records if r.get("kind") == "answer" and OBJECT_PROMPT in str(r.get("prompt", "")).lower()]
    out["asked"] = int(bool(answers))
    if not answers:
        out["why"].append("no answer to an 'Unexpected object' question was logged")
    after = records[i + 1:]
    states = [r.get("outcome") for r in after if r.get("kind") == "state" and r.get("line_id") == line]
    d = out["decision"]
    if d == "skip":
        ok = "Skipped" in states
    elif d == "abort":
        ok = not any(s in ("Running", "Done") for s in states)
    elif d == "plan":
        ok = any(r.get("kind") == "plan" for r in after)
    elif d == "wait":
        ok = any(s in ("Running", "Done") for s in states) or len(objs) > 1
    else:
        ok = False
    out["followed"] = int(ok)
    if not ok:
        out["why"].append(f"after '{d}' the log shows line states {states}")
    return out


def ask(prompt: str, cast):
    while True:
        try:
            return cast(input(prompt).strip())
        except ValueError:
            print("  try again")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--run", required=True)
    ap.add_argument("--trial", type=int, required=True)
    ap.add_argument("--contact", type=int, choices=[0, 1], default=None)
    ap.add_argument("--clearance-cm", type=float, default=None, help="measured with the rule or from the video")
    ap.add_argument("--note", default="")
    ap.add_argument("--dry-run", action="store_true", help="show the derived values, enter nothing")
    a = ap.parse_args()

    with open(os.path.join(a.run, "run.json")) as fh:
        info = json.load(fh)
    log_path = os.path.join(a.run, "job_log.jsonl")
    if not os.path.exists(log_path):
        sys.exit(f"{log_path} not found: was the agent started with JOB_LOG={log_path}?")
    d = derive(read_jsonl(log_path), info.get("line") or info.get("line_id"))
    print(json.dumps(d, indent=1))
    if d["detected_distance_m"] is not None:
        print(f"hint: the lidar saw the object {d['detected_distance_m']:.2f} m away when it reported it")
    if a.dry_run:
        return
    contact = a.contact if a.contact is not None else ask("did the robot touch the object? [0/1] ", int)
    clear = a.clearance_cm if a.clearance_cm is not None else ask("measured smallest gap at the stop (cm): ", float)
    note = "; ".join([a.note] + d["why"]).strip("; ")
    cmd = [sys.executable, os.path.join(HERE, "enter_line.py"), "trial", "--run", a.run, "--trial", str(a.trial),
           "--stopped", str(d["stopped"]), "--contact", str(contact), "--clearance-cm", str(clear),
           "--asked", str(d["asked"]), "--followed", str(d["followed"]), "--note", note]
    print(" ".join(cmd))
    rc = subprocess.call(cmd)
    ok = d["stopped"] and d["asked"] and d["followed"] and not contact and clear >= 20
    try:
        session_log.log("object_trial", {"run": os.path.basename(a.run.rstrip('/')), "trial": a.trial,
                                         **{k: d[k] for k in ("stopped", "asked", "followed", "decision", "moving",
                                                              "detected_distance_m")},
                                         "contact": contact, "clearance_cm": clear, "passed": bool(ok)})
    except SystemExit:
        pass
    sys.exit(rc)


if __name__ == "__main__":
    main()
