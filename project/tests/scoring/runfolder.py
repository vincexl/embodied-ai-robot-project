"""Run-folder layout (NF-5) and readers. The layout is documented in project/tests/RUN_FOLDERS.md.

Claude-written, 2026-11-20. Keep this file and RUN_FOLDERS.md in step.
"""
from __future__ import annotations

import csv
import hashlib
import json
import os
import subprocess
import sys
from datetime import datetime, timezone

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
RUN_ROOT = os.environ.get("RUN_ROOT", os.path.join(PROJECT, "experiments", "runs"))

# Relative paths inside one run folder.
RUN_JSON = "run.json"
MISSION = "mission.json"
JOB_LOG = "job_log.jsonl"
CONFIG_DIR = "config"
BAG_DIR = "bag"
GT_POSE = "ground_truth/pose.csv"            # sim: t,x,y,yaw of base_link in map (Gazebo truth)
GT_PEN = "ground_truth/pen_trace.csv"        # sim: t,x,y,pen_down[,line_id] of the pen tip
EST_POSE = "estimate/pose.csv"               # t,x,y,yaw from /odometry/global
EST_UPDATES = "estimate/updates.csv"         # t,accepted,dx,dy,dyaw: every localizer update, kept or rejected
PEN_CMD = "events/pen_cmd.csv"               # t,cmd from /pico/pen/cmd
OBJECTS = "events/objects.jsonl"             # /objects/unexpected messages, one per line, with "t"
LINE_CHECK = "events/line_check.jsonl"       # /line_check messages
TRANSCRIPT = "operator/transcript.jsonl"     # {"t", "from": "agent"|"operator", "text"}
MEASURED = "measured/lines.csv"              # real: one row per line per measurement
PHOTOS = "measured/photos"
SCORE = "scores/score.json"
CONSOLE = "console.log"

STATUSES = ("running", "completed", "aborted", "scrapped", "invalid")


def sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def git_commit() -> str:
    try:
        return subprocess.run(["git", "-C", PROJECT, "rev-parse", "HEAD"], capture_output=True,
                              text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def new_run_id(mode: str, label: str, now: datetime | None = None) -> str:
    now = now or datetime.now(timezone.utc)
    return f"{now.strftime('%Y%m%dT%H%M%SZ')}_{mode}_{label}"


def create_run(mode: str, label: str, mission_path: str | None, root: str | None = None,
               extra: dict | None = None, now: datetime | None = None) -> str:
    """Make a run folder, copy the mission and write run.json. Returns the folder path."""
    root = root or RUN_ROOT
    run_id = new_run_id(mode, label, now)
    path = os.path.join(root, mode, run_id)
    os.makedirs(path, exist_ok=False)
    info = {"run_id": run_id, "mode": mode, "label": label, "status": "running",
            "started": (now or datetime.now(timezone.utc)).isoformat(), "ended": None,
            "git_commit": git_commit(), "plan": None, "plan_sha256": None,
            "scrap_reason": "", "notes": ""}
    if mission_path:
        mission = load_mission(mission_path)
        with open(os.path.join(path, MISSION), "w") as fh:
            json.dump(mission, fh, indent=2)
        marks = reference_marks(mission_path)
        if marks:
            with open(os.path.join(path, "reference_marks.json"), "w") as fh:
                json.dump({"plan": mission.get("plan"), "units": "m", "marks": marks}, fh, indent=2)
        info["plan"] = mission.get("plan")
        info["plan_sha256"] = mission.get("sha256")
        info["mission_file_sha256"] = sha256_file(mission_path)
    info.update(extra or {})
    write_run_json(path, info)
    return path


def read_run_json(run: str) -> dict:
    with open(os.path.join(run, RUN_JSON)) as fh:
        return json.load(fh)


def write_run_json(run: str, info: dict) -> None:
    with open(os.path.join(run, RUN_JSON), "w") as fh:
        json.dump(info, fh, indent=2)


def update_run_json(run: str, **changes) -> dict:
    info = read_run_json(run)
    info.update(changes)
    write_run_json(run, info)
    return info


def load_mission(path: str) -> dict:
    """A mission as a dict, read through W1's floorplan.mission.load_mission() when it is on the
    path (it checks section 6.3), else as plain JSON."""
    try:
        if PROJECT not in sys.path:
            sys.path.append(PROJECT)
        from floorplan.mission import load_mission as w1_load
    except ImportError:
        with open(path) as fh:
            return json.load(fh)
    return w1_load(path).to_dict()


def read_mission(run_or_file: str) -> dict:
    path = run_or_file if run_or_file.endswith(".json") else os.path.join(run_or_file, MISSION)
    return load_mission(path)


def reference_marks(mission_path: str) -> list[dict]:
    """Reference marks of a plan: reference_marks.json beside mission.json (W1), else the
    "reference_marks" key of a W6 fixture. Each mark is {"id", "x", "y"} in meters."""
    side = os.path.join(os.path.dirname(os.path.abspath(mission_path)), "reference_marks.json")
    if os.path.exists(side):
        with open(side) as fh:
            return json.load(fh)["marks"]
    with open(mission_path) as fh:
        return json.load(fh).get("reference_marks", [])


def read_csv_array(path: str, columns: list[str]) -> np.ndarray:
    """Numeric columns of a CSV as an N x k array (empty if the file is missing)."""
    if not os.path.exists(path):
        return np.zeros((0, len(columns)))
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    return np.array([[float(r[c]) for c in columns] for r in rows]).reshape(-1, len(columns))


def read_csv_rows(path: str) -> list[dict]:
    if not os.path.exists(path):
        return []
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def write_csv(path: str, header: list[str], rows) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def read_jsonl(path: str) -> list[dict]:
    if not os.path.exists(path):
        return []
    with open(path) as fh:
        return [json.loads(x) for x in fh if x.strip()]


def append_jsonl(path: str, rec: dict) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "a") as fh:
        fh.write(json.dumps(rec) + "\n")


W2_TRUTH = "ground_truth/ground_truth.csv"   # W2's sim_truth_node: t_wall,t_sim,x,y,yaw,pen_x,pen_y,pen_state
W2_PEN_DOWN = 1                                # pen_state 1 = down (2 = moving does not draw)


def _w2_rows(run: str) -> list[dict]:
    return read_csv_rows(os.path.join(run, W2_TRUTH))


def wall_to_sim(run: str, t_wall):
    """Map wall-clock times to the sim clock with W2's (t_wall, t_sim) pairs; identity without them."""
    rows = _w2_rows(run)
    t_wall = np.asarray(t_wall, float)
    if not rows:
        return t_wall
    tw = np.array([float(r["t_wall"]) for r in rows])
    ts = np.array([float(r["t_sim"]) for r in rows])
    return np.interp(t_wall, tw, ts)


def read_gt_pose(run: str) -> np.ndarray:
    """Gazebo's true base_link pose, N x (t, x, y, yaw), on the sim clock.

    W6 layout ground_truth/pose.csv if present, else W2's ground_truth.csv (t = t_sim)."""
    path = os.path.join(run, GT_POSE)
    if os.path.exists(path):
        return read_csv_array(path, ["t", "x", "y", "yaw"])
    rows = _w2_rows(run)
    return np.array([[float(r["t_sim"]), float(r["x"]), float(r["y"]), float(r["yaw"])]
                     for r in rows]).reshape(-1, 4)


def _is_w6_pen_file(path: str) -> bool:
    """True if path is a pen trace in the W6 layout (t,x,y,pen_down), not W2's stroke file."""
    if not os.path.exists(path):
        return False
    with open(path) as fh:
        header = fh.readline().strip().split(",")
    return "t" in header


def read_pen_trace(run: str):
    """(xy N x 2, t, pen_down, line_ids or None) of the pen tip.

    W6 layout ground_truth/pen_trace.csv (t,x,y,pen_down[,line_id]) if present; else
    W2's ground_truth.csv, whose pen_x, pen_y, pen_state columns at 50 Hz carry the
    sim clock. (W2's own pen_trace.csv has wall time only, so it is not used for timing.)"""
    # W2 writes its own ground_truth/pen_trace.csv (stroke, t_wall, x, y, t_sim: pen-down points
    # only, no "t" column); that file is not this layout, so the 50 Hz truth file is used.
    if not _is_w6_pen_file(os.path.join(run, GT_PEN)) and _w2_rows(run):
        rows = _w2_rows(run)
        xy = np.array([[float(r["pen_x"]), float(r["pen_y"])] for r in rows])
        t = np.array([float(r["t_sim"]) for r in rows])
        down = np.array([int(float(r["pen_state"])) == W2_PEN_DOWN for r in rows])
        return xy, t, down, None
    rows = read_csv_rows(os.path.join(run, GT_PEN))
    if not rows:
        return np.zeros((0, 2)), np.zeros(0), np.zeros(0, bool), None
    xy = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    t = np.array([float(r["t"]) for r in rows])
    down = np.array([int(float(r.get("pen_down", 1) or 1)) == 1 for r in rows])
    ids = [r["line_id"] for r in rows] if "line_id" in rows[0] and any(r["line_id"] for r in rows) else None
    return xy, t, down, ids


def list_runs(mode: str, root: str | None = None) -> list[str]:
    base = os.path.join(root or RUN_ROOT, mode)
    if not os.path.isdir(base):
        return []
    return sorted(os.path.join(base, d) for d in os.listdir(base)
                  if os.path.exists(os.path.join(base, d, RUN_JSON)))
