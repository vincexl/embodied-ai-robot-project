#!/usr/bin/env python3
"""Clean results/square_runs.csv into results/square_runs_clean.csv. The raw file is never changed.

Every correction is listed below with its reason, so the cleaning can be reviewed and
rerun. Rows are never deleted: a run that should be left out of an analysis gets a flag
and the estimates it affects listed in exclude_estimates (the tape result always stays in);
the analysis decides.

    python3 clean_square_runs.py
"""
import csv
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(os.path.dirname(HERE), "results")
RAW = os.path.join(RESULTS, "square_runs.csv")
CLEAN = os.path.join(RESULTS, "square_runs_clean.csv")
SOURCES = ("lidar_ekf", "nolidar_ekf", "wheels")

# ---- Corrections: (firmware, run) -> {column: new value}, with the reason ------------------
CORRECTIONS = {
    ("open_loop", 7): ({"tape_forward_cm": -0.47},
                       "Tape forward entered wrong; the run's own note gives -0.47 cm."),
    ("open_loop", 9): ({"notes": ""},
                       "Notes held a stray backslash."),
}

# ---- Flags: kept in the data, reviewed before analysis --------------------------------------
FLAGS = {   # (firmware, run): (flag, estimates to leave out, reason)
    ("open_loop", 8): ("wheel_odometry_outlier", ["lidar_ekf", "nolidar_ekf", "wheels"],
                       "Wheels-only estimate ended 48 cm and -17.5 deg off while the tape shows "
                       "0.8 cm and both EKFs a 0.6 deg turn: likely wheel slip or an encoder "
                       "glitch, which also feeds both EKFs. The tape result is valid; this run's "
                       "estimate errors are not comparable."),
    ("pid_checkB", 21): ("aborted", ["lidar_ekf", "nolidar_ekf", "wheels"],
                         "Stopped by the operator partway through the square (ended at -50 deg "
                         "turn); no tape result. Repeated as the next run. Leave out entirely."),
    ("pid_checkB", 22): ("not_driven", ["lidar_ekf", "nolidar_ekf", "wheels"],
                         "move_test.py refused to drive: no /scan, because the lidar node shut "
                         "down after the Pico rebooted during run 21. No data. Leave out entirely."),
    ("pid_checkB", 23): ("scrapped", ["lidar_ekf", "nolidar_ekf", "wheels"],
                         "Scrapped by the operator: no tape measurement. Repeated as the next run."),
    ("pid_checkB", 24): ("scrapped", ["lidar_ekf", "nolidar_ekf", "wheels"],
                         "Scrapped by the operator: no tape measurement. Repeated as the next run."),
    ("pid_checkB", 26): ("not_driven", ["lidar_ekf", "nolidar_ekf", "wheels"],
                         "move_test.py refused to drive: no /scan. The lidar stopped sending at "
                         "18:43 UTC with the car at rest (no Pico reboot). No data."),
    ("pid_slamtune", 30): ("slam_stale", ["slam"],
                           "slam_toolbox's last update came ~42 cm before the end of the run, so "
                           "its end position is stale. The EKF estimates are unaffected."),
    ("pid_slamtune", 31): ("nolidar_ekf_outlier", ["nolidar_ekf"],
                           "EKF without lidar ended 44 cm and -13 deg off while the tape shows 13.9 cm "
                           "and the lidar EKF 2.7 cm: the same pattern as pid run 19 (IMU heading glitch)."),
    ("pid", 19): ("nolidar_ekf_outlier", ["nolidar_ekf"],
                  "EKF without lidar ended 44 cm and 20.6 deg off while the tape shows 7.7 cm and "
                  "the lidar EKF 2 cm: likely an IMU heading glitch. Only that estimate is left out."),
}
CONFIRM = {
    ("open_loop", 2): "tape forward exactly 0.0: measured, or not entered?",
    ("open_loop", 3): "tape forward exactly 0.0: measured, or not entered?",
    ("open_loop", 5): "tape forward exactly 0.0: measured, or not entered?",
    ("open_loop", 9): "tape forward exactly 0.0, and left 9.51 equals run 10's forward -9.51: check",
    ("open_loop", 10): "forward -9.51 equals run 9's left 9.51: check",
    ("pid", 11): "tape left exactly 0.0: measured, or not entered?",
    ("pid", 12): "tape forward exactly 0.0: measured, or not entered?",
    ("pid_checkB", 28): "tape forward and left both exactly -1.61: check",
}


def recompute(row):
    """Recompute everything derived from the tape (after a correction)."""
    fwd, left = float(row["tape_forward_cm"]), float(row["tape_left_cm"])
    row["tape_return_err_cm"] = round(math.hypot(fwd, left), 2)
    for key in SOURCES:
        f, l = float(row[f"{key}_forward_cm"]), float(row[f"{key}_left_cm"])
        row[f"{key}_err_cm"] = round(math.hypot(f - fwd, l - left), 2)


def battery_block(v):
    if v == "":
        return ""
    v = float(v)
    if v < 11.5:
        return "A_10.7-11.1V"
    return "C_11.9-12.1V" if v < 12.15 else "B_12.2-12.5V"


def main():
    rows = list(csv.DictReader(open(RAW)))
    fields = list(rows[0].keys()) + ["battery_block", "flag", "exclude_estimates",
                                     "needs_confirmation", "cleaning_log"]
    for row in rows:
        key = (row["firmware"], int(row["run"]))
        log = []
        if key in CORRECTIONS:
            changes, reason = CORRECTIONS[key]
            for col, value in changes.items():
                log.append(f"{col}: {row[col]!r} -> {value!r}")
                row[col] = value
            recompute(row)
            log.append(reason)
        flag, excluded, why = FLAGS.get(key, ("", [], ""))
        row["flag"] = flag
        row["exclude_estimates"] = ";".join(excluded)
        if why:
            log.append(why)
        row["needs_confirmation"] = CONFIRM.get(key, "")
        row["battery_block"] = battery_block(row["battery_v"])
        row["cleaning_log"] = " | ".join(log)

    with open(CLEAN, "w", newline="") as fh:
        out = csv.DictWriter(fh, fieldnames=fields)
        out.writeheader()
        out.writerows(rows)
    print(f"{len(rows)} rows -> {CLEAN}")
    for row in rows:
        if row["cleaning_log"] or row["needs_confirmation"]:
            print(f"  run {row['run']}: {row['cleaning_log'] or '-'}"
                  + (f"  [confirm: {row['needs_confirmation']}]" if row["needs_confirmation"] else ""))


if __name__ == "__main__":
    main()
