#!/usr/bin/env python3
"""Session log for the real-world test day: one folder per session, every check appended.

Claude-written, 2026-11-21. Plain Python 3 (no ROS, no extra packages), so it runs on the
host and in the containers. The other tools in this folder (pen_bench_test.py,
startup_check.py, beam_check.py, capture_end.py, trial_report.py) write through it too.

Folder: project/experiments/real_world/sessions/<YYYY-MM-DD>/
    log.jsonl      append-only: one JSON record per check, with its time ("ts")
    notes.md       free notes (template written once)
    photos/        photos named as GUIDE.html lists them
    summary.md     written by `summary`
The session used is $SESSION if set, else the newest folder (or today's for `start`).

    python3 session_log.py start
    python3 session_log.py firmware --board pico --uf2 ../../firmware/pico_fusion_lidar/build/pico_fusion.uf2
    python3 session_log.py firmware --board esp32cam --note "pio run -t upload, commit abc123"
    python3 session_log.py sheet            # asks for the six reference-mark distances
    python3 session_log.py calibration      # records perception/config/camera_down.yaml
    python3 session_log.py record battery_start --value 12.4 --note "at rest"
    python3 session_log.py photos           # which expected photos exist
    python3 session_log.py summary
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SESSIONS = os.path.join(HERE, "sessions")
MARKS = os.path.join(REPO, "maps", "paper_test", "reference_marks.json")
PEN_CONFIG = os.path.join(REPO, "project", "firmware", "pico_fusion_lidar", "pen_config.h")
CAMERA_YAML = os.path.join(REPO, "project", "perception", "config", "camera_down.yaml")
SHEET_TOL_MM = 1.0           # PROTOCOL.md section 3: every mark distance within 1 mm
SHEET_PAIRS = [("R1", "R2"), ("R2", "R3"), ("R3", "R4"), ("R4", "R1"), ("R1", "R3"), ("R2", "R4")]

# The photos GUIDE.html asks for, by step (checked by `photos`; extra photos are fine).
EXPECTED_PHOTOS = {
    "s3_press_strokes": "press test strokes with labels and a rule",
    "s3_hold_before": "holding test, carriage height before",
    "s3_hold_after": "holding test, carriage height after 60 s",
    "s3_camera_stream": "screenshot of the camera stream",
    "s4_pen_vs_lidar_up": "side view, pen up, rule beside lidar and pen",
    "s4_pen_vs_lidar_down": "side view, pen down",
    "s5_robot_on_target": "robot on the calibration target",
    "s5_calibration_frame": "the calibration frame",
    "s6_sheet_overview": "whole sheet with boxes, from above",
    "s6_mark_R1": "reference mark R1 with rule", "s6_mark_R2": "R2", "s6_mark_R3": "R3",
    "s6_mark_R4": "R4", "s6_dock": "dock mark",
    "s7_startup_terminals": "terminals at the first start-up",
}


# ----- session folder and records --------------------------------------------------------

def session_dir(create: bool = False) -> str:
    """$SESSION, else the newest session folder; with create, today's folder."""
    if os.environ.get("SESSION"):
        path = os.environ["SESSION"]
    elif create:
        path = os.path.join(SESSIONS, datetime.now().strftime("%Y-%m-%d"))
    else:
        days = sorted(d for d in os.listdir(SESSIONS)) if os.path.isdir(SESSIONS) else []
        if not days:
            sys.exit("no session yet: run `python3 session_log.py start` first")
        path = os.path.join(SESSIONS, days[-1])
    if create:
        os.makedirs(os.path.join(path, "photos"), exist_ok=True)
    elif not os.path.isdir(path):
        sys.exit(f"session folder {path} does not exist")
    return path


def log(kind: str, data: dict, session: str | None = None) -> dict:
    """Append one record to the session's log.jsonl and return it."""
    folder = session or session_dir()
    rec = {"ts": datetime.now(timezone.utc).isoformat(timespec="seconds"), "kind": kind, **data}
    with open(os.path.join(folder, "log.jsonl"), "a", encoding="utf-8") as fh:
        fh.write(json.dumps(rec) + "\n")
    return rec


def read_log(session: str | None = None) -> list[dict]:
    path = os.path.join(session or session_dir(), "log.jsonl")
    if not os.path.exists(path):
        return []
    with open(path, encoding="utf-8") as fh:
        return [json.loads(line) for line in fh if line.strip()]


def git_commit() -> str:
    try:
        rev = subprocess.run(["git", "-C", REPO, "rev-parse", "--short", "HEAD"],
                             capture_output=True, text=True, timeout=10).stdout.strip()
        dirty = subprocess.run(["git", "-C", REPO, "status", "--porcelain", "--untracked-files=no"],
                               capture_output=True, text=True, timeout=10).stdout.strip()
        return rev + ("+dirty" if dirty else "") if rev else "unknown"
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for block in iter(lambda: fh.read(1 << 16), b""):
            h.update(block)
    return h.hexdigest()


# ----- pure helpers (unit-tested) --------------------------------------------------------

def parse_pen_config(text: str) -> dict:
    """The #define PEN_* numbers of pen_config.h."""
    out = {}
    for name, value in re.findall(r"^\s*#define\s+(PEN_\w+)\s+([-\d.]+)f?", text, re.M):
        out[name] = float(value) if "." in value else int(value)
    return out


def sheet_check(measured_mm: dict, marks: list[dict]) -> dict:
    """Compare the six measured mark distances (mm, keyed 'R1-R2') with the drawing."""
    pos = {m["id"]: (m["x"], m["y"]) for m in marks}
    rows = []
    for a, b in SHEET_PAIRS:
        key = f"{a}-{b}"
        drawn = 1000.0 * math.dist(pos[a], pos[b])
        got = measured_mm.get(key)
        err = None if got is None else got - drawn
        rows.append({"pair": key, "drawing_mm": round(drawn, 1), "measured_mm": got,
                     "error_mm": None if err is None else round(err, 1),
                     "ok": err is not None and abs(err) <= SHEET_TOL_MM})
    return {"rows": rows, "passed": all(r["ok"] for r in rows), "tolerance_mm": SHEET_TOL_MM}


def photo_status(files: list[str]) -> dict:
    """Which expected photo prefixes have at least one file."""
    stems = [os.path.splitext(f)[0] for f in files]
    return {p: any(s.startswith(p) for s in stems) for p in EXPECTED_PHOTOS}


# ----- commands ----------------------------------------------------------------------------

def cmd_start(args) -> None:
    folder = session_dir(create=True)
    notes = os.path.join(folder, "notes.md")
    if not os.path.exists(notes):
        with open(notes, "w", encoding="utf-8") as fh:
            fh.write(f"# Session {os.path.basename(folder)}\n\nOperator: \nHelper (person trials): \n"
                     "Room: floor type, lighting\n\n## Problems and changes\n\n## Video files\n\n")
    rec = log("session_start", {"git_commit": git_commit(), "note": args.note}, folder)
    print(f"session folder: {folder}\n(set SESSION={folder} in other terminals to be explicit)")
    print(json.dumps(rec))


def cmd_firmware(args) -> None:
    data = {"board": args.board, "note": args.note}
    if args.uf2:
        data.update(file=os.path.relpath(os.path.abspath(args.uf2), REPO), sha256=sha256(args.uf2),
                    built=datetime.fromtimestamp(os.path.getmtime(args.uf2)).isoformat(timespec="seconds"))
    if args.board == "pico" and os.path.exists(PEN_CONFIG):
        with open(PEN_CONFIG, encoding="utf-8") as fh:
            cfg = parse_pen_config(fh.read())
        data["pen_config"] = {k: cfg[k] for k in ("PEN_SPAN_STEPS", "PEN_PRESS_STEPS", "PEN_STEPS_PER_MM")
                              if k in cfg}
    data["git_commit"] = git_commit()
    print(json.dumps(log("firmware", data)))


def cmd_sheet(args) -> None:
    with open(MARKS, encoding="utf-8") as fh:
        marks = json.load(fh)["marks"]
    measured = {}
    given = dict(kv.split("=") for kv in args.d) if args.d else {}
    for a, b in SHEET_PAIRS:
        key = f"{a}-{b}"
        raw = given.get(key) or given.get(f"{a}{b}") or input(f"measured {key} (mm): ")
        measured[key] = float(raw)
    res = sheet_check(measured, marks)
    for r in res["rows"]:
        print(f"{r['pair']:6s} drawing {r['drawing_mm']:7.1f}  measured {r['measured_mm']:7.1f}  "
              f"error {r['error_mm']:+5.1f}  {'ok' if r['ok'] else 'OFF: fix the sheet'}")
    print("sheet", "PASSED" if res["passed"] else "NOT PASSED (every distance within 1 mm)")
    log("sheet_check", res)


def cmd_calibration(args) -> None:
    if not os.path.exists(CAMERA_YAML):
        sys.exit(f"{CAMERA_YAML} not found: run calibrate_camera.py first")
    with open(CAMERA_YAML, encoding="utf-8") as fh:
        text = fh.read()
    keep = {}
    for key in ("calibrated", "fit_rms_mm", "fit_max_mm", "mm_per_px", "camera_center_from_pen_mm",
                "camera_center_in_base_m"):
        m = re.search(rf"^\s*{key}:\s*(.+)$", text, re.M)      # top level or nested
        if m:
            keep[key] = m.group(1).strip()
    keep.update(sha256=sha256(CAMERA_YAML), check_offset_mm=args.offset_mm, check_angle_deg=args.angle_deg)
    print(json.dumps(log("camera_calibration", keep)))


def cmd_record(args) -> None:
    data = {"key": args.key, "value": args.value, "note": args.note}
    if args.passed is not None:
        data["passed"] = bool(args.passed)
    print(json.dumps(log("record", data)))


def cmd_photos(args) -> None:
    folder = os.path.join(session_dir(), "photos")
    st = photo_status(os.listdir(folder) if os.path.isdir(folder) else [])
    for p, ok in st.items():
        print(f"[{'x' if ok else ' '}] {p:24s} {EXPECTED_PHOTOS[p]}")
    print(f"{sum(st.values())}/{len(st)} expected photos present in {folder}")


def cmd_summary(args) -> None:
    folder = session_dir()
    lines = [f"# Session summary {os.path.basename(folder)}", ""]
    for r in read_log(folder):
        body = {k: v for k, v in r.items() if k not in ("ts", "kind")}
        verdict = ""
        if "passed" in r:
            verdict = " PASS" if r["passed"] else " FAIL"
        lines.append(f"- {r['ts']} **{r['kind']}**{verdict}: `{json.dumps(body)[:300]}`")
    text = "\n".join(lines) + "\n"
    with open(os.path.join(folder, "summary.md"), "w", encoding="utf-8") as fh:
        fh.write(text)
    print(text)


def main() -> None:
    ap = argparse.ArgumentParser(description="Real-world test session log")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("start"); p.add_argument("--note", default="")
    p = sub.add_parser("firmware")
    p.add_argument("--board", required=True, choices=["pico", "pen_bench", "esp32cam"])
    p.add_argument("--uf2", default=None, help="the .uf2 file flashed (Pico)")
    p.add_argument("--note", default="")
    p = sub.add_parser("sheet"); p.add_argument("--d", nargs="*", help="R1-R2=1900.5 ... (else asks)")
    p = sub.add_parser("calibration")
    p.add_argument("--offset-mm", type=float, default=None, help="/line_check offset_mm in the hand-line check")
    p.add_argument("--angle-deg", type=float, default=None, help="/line_check angle_deg in the same check")
    p = sub.add_parser("record")
    p.add_argument("key"); p.add_argument("--value", default=None)
    p.add_argument("--passed", type=int, choices=[0, 1], default=None); p.add_argument("--note", default="")
    sub.add_parser("photos")
    sub.add_parser("summary")
    args = ap.parse_args()
    {"start": cmd_start, "firmware": cmd_firmware, "sheet": cmd_sheet, "calibration": cmd_calibration,
     "record": cmd_record, "photos": cmd_photos, "summary": cmd_summary}[args.cmd](args)


if __name__ == "__main__":
    main()
