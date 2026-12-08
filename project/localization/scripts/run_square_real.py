#!/usr/bin/env python3
"""One square-test run on the real robot, recorded as one row of a CSV file.

For each run it:
  1. starts the localization launch fresh (both EKFs at 0, an empty slam_toolbox map),
     with the car on its start mark;
  2. records where each estimate starts;
  3. drives the square with move_test.py, steering by the chosen estimate;
  4. records where each estimate ends, then stops the launch;
  5. asks you for the tape measurement and writes everything to the CSV.

The lidar node must already be running in its own shell (ros2 launch my_rplidar ...).

    python3 run_square_real.py --firmware open_loop --direction ccw
    python3 run_square_real.py --firmware pid --direction cw --run 7
    python3 run_square_real.py --firmware open_loop --direction ccw --dry-run   # no driving

Tape measurement, after each run: where the car's reference point (the midpoint
between the wheel axles) ended, relative to the start mark, along the start heading:
"forward" (cm, + = ahead of the mark) and "left" (cm, + = to the left).
"""
import argparse
import csv
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.node import Node

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(os.path.dirname(HERE), "launch", "localization.launch.py")
DEFAULT_CSV = os.path.join(os.path.dirname(HERE), "results", "square_runs.csv")
FEEDBACK = {"global": "/odometry/global", "filtered": "/odometry/filtered"}
SOURCES = {"lidar_ekf": "/odometry/global", "nolidar_ekf": "/odometry/filtered",
           "wheels": "/wheel/odom"}
COLUMNS = ["run", "time", "firmware", "steered_by", "direction", "side_m", "battery_v",
           "tape_forward_cm", "tape_left_cm", "tape_return_err_cm"]
for key in SOURCES:
    COLUMNS += [f"{key}_forward_cm", f"{key}_left_cm", f"{key}_turn_deg", f"{key}_err_cm"]
# What slam_toolbox sent during the run: how many positions, and the uncertainty it
# reported (median standard deviation). A huge heading value means the lidar EKF
# gives the lidar's heading no weight.
COLUMNS += ["slam_pose_updates", "slam_xy_std_cm", "slam_yaw_std_deg",
            "slam_forward_cm", "slam_left_cm", "slam_turn_deg", "slam_err_cm",
            "slam_last_update_s_before_end", "notes"]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Poses(Node):
    def __init__(self):
        super().__init__("square_recorder")
        self.lock = threading.Lock()
        self.latest = {k: None for k in SOURCES}
        for key, topic in SOURCES.items():
            self.create_subscription(Odometry, topic,
                                     lambda m, k=key: self.keep(k, m), 10)
        self.slam = []          # (x-y std in m, yaw std in rad) of each /pose message
        self.slam_last = None   # its last (x, y, yaw) in the map frame
        self.slam_last_time = None
        self.recording = False
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_slam, 10)
        # Firmware with the battery sensor: /pico/drive/status = [status, battery_mV]
        self.battery_v = None
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self.on_status,
                                 qos_profile_sensor_data)   # the Pico sends it best effort
        # slam_toolbox publishes /map only after it has processed scans: proof that it is
        # connected to /scan (some launches never connect, and the lidar EKF then runs blind).
        self.map_seen = False
        self.create_subscription(OccupancyGrid, "/map", self.on_map, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_map(self, msg):
        self.map_seen = True

    def on_status(self, msg):
        if len(msg.data) >= 2 and msg.data[1] > 0:
            self.battery_v = msg.data[1] / 1000.0

    def on_slam(self, msg):
        c = msg.pose.covariance          # 6 x 6, row-major: x, y, z, roll, pitch, yaw
        if self.recording:
            p = msg.pose.pose
            with self.lock:
                self.slam.append((math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0))))
                # Its own last position. The map frame starts at the car's start pose,
                # so this is already the motion since the start.
                self.slam_last = (p.position.x, p.position.y, yaw_of(p.orientation))
                self.slam_last_time = time.time()

    def keep(self, key, msg):
        p = msg.pose.pose
        with self.lock:
            self.latest[key] = (p.position.x, p.position.y, yaw_of(p.orientation))

    def snapshot(self):
        with self.lock:
            return dict(self.latest)


def change(start, end):
    """Motion from start to end in the start pose's frame: forward (m), left (m), turn (rad)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return dx * c + dy * s, -dx * s + dy * c, wrap(end[2] - start[2])


def ask_float(prompt, allow_blank=False):
    while True:
        text = input(prompt).strip()
        if allow_blank and text == "":
            return None
        try:
            return float(text)
        except ValueError:
            print("  Please type a number" + (" or press Enter to skip." if allow_blank else "."))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--firmware", required=True, help="label, e.g. open_loop or pid")
    ap.add_argument("--direction", required=True, choices=["ccw", "cw"])
    ap.add_argument("--steer", default="global", choices=list(FEEDBACK),
                    help="global = EKF with lidar (default), filtered = without")
    ap.add_argument("--side", type=float, default=1.0)
    ap.add_argument("--run", type=int, default=None, help="run number (default: next free)")
    ap.add_argument("--csv", default=DEFAULT_CSV)
    ap.add_argument("--dry-run", action="store_true", help="everything except driving")
    ap.add_argument("--battery", type=float, default=None, help="battery voltage (skips the prompt)")
    ap.add_argument("--no-wait", action="store_true",
                    help="do not wait for Enter: the car is already on its start mark")
    ap.add_argument("--tape-later", action="store_true",
                    help="save the run without the tape numbers; add them with set_tape.py")
    args = ap.parse_args()

    # A launch already running in another shell would give two copies of each filter.
    nodes = subprocess.run(["ros2", "node", "list"], capture_output=True, text=True).stdout
    if "/ekf_lidar_node" in nodes or "/slam_toolbox" in nodes:
        raise SystemExit("The localization launch is already running in another shell. "
                         "Stop it (Ctrl+C there): this script starts a fresh one for every run.")

    os.makedirs(os.path.dirname(args.csv), exist_ok=True)
    rows = list(csv.DictReader(open(args.csv))) if os.path.exists(args.csv) else []
    run = args.run if args.run is not None else len(rows) + 1
    if args.battery is not None or args.no_wait:
        battery = args.battery
    else:
        battery = ask_float(f"Run {run}: battery voltage (V), or Enter to skip: ", allow_blank=True)
    if not args.no_wait:
        input("Put the car on its start mark, facing the start direction, then press Enter. ")

    # 1. fresh localization: both EKFs at 0 and an empty map, at the start mark
    # Keep each run's launch output: slam_toolbox's messages explain a run with no lidar updates.
    log_dir = os.path.join(os.path.dirname(args.csv), "launch_logs")
    os.makedirs(log_dir, exist_ok=True)
    launch_log = open(os.path.join(log_dir, f"run_{run}_{time.strftime('%H%M%S')}.log"), "w")
    launch = subprocess.Popen(["ros2", "launch", LAUNCH], stdout=launch_log,
                              stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = Poses()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        print("Starting the localization launch...")
        deadline = time.time() + 30
        while time.time() < deadline and None in node.snapshot().values():
            time.sleep(0.2)
        missing = [k for k, v in node.snapshot().items() if v is None]
        if missing:
            raise SystemExit(f"No data from {', '.join(SOURCES[k] for k in missing)} after 30 s. "
                             "Are the Pico and the micro-ROS agent running?")
        deadline = time.time() + 20
        while time.time() < deadline and not node.map_seen:
            time.sleep(0.2)
        if not node.map_seen:
            raise SystemExit("slam_toolbox made no map within 20 s: it is not receiving /scan. "
                             "Not driving. Run again (a fresh launch usually connects).")
        time.sleep(3.0)                     # let both EKFs settle at the start pose
        start = node.snapshot()
        node.recording = True
        if battery is None and node.battery_v is not None:
            battery = round(node.battery_v, 2)      # measured by the Pico's sensor
            print(f"Battery (from the Pico): {battery:.2f} V")

        # 2. drive (move_test.py checks that /scan is arriving when steering by global)
        if args.dry_run:
            print("Dry run: not driving.")
        else:
            cmd = ["python3", os.path.join(HERE, "move_test.py"), "square", str(args.side),
                   "--feedback", FEEDBACK[args.steer]] + (["--cw"] if args.direction == "cw" else [])
            print("Driving: " + " ".join(cmd[2:]))
            result = subprocess.run(cmd, cwd=HERE)
            if result.returncode != 0:
                print("move_test.py stopped with an error; the run is still recorded, add a note.")
        time.sleep(1.5)                     # the car has stopped; let the last estimates arrive
        end = node.snapshot()
        end_time = time.time()
        node.recording = False
        with node.lock:
            slam = list(node.slam)
            slam_last = node.slam_last
            slam_age = None if node.slam_last_time is None else end_time - node.slam_last_time
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()

    # 3. the tape measurement (now, or later with set_tape.py)
    if args.tape_later:
        fwd = left = None
        notes = ""
    else:
        print("\nMeasure where the car's reference point ended, relative to the start mark,")
        print("along the start heading.")
        fwd = ask_float("  forward (cm, + = ahead of the mark): ")
        left = ask_float("  left    (cm, + = to the left):      ")
        notes = input("  notes (Enter for none): ").strip()

    row = {"run": run, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "firmware": args.firmware,
           "steered_by": FEEDBACK[args.steer], "direction": args.direction, "side_m": args.side,
           "battery_v": "" if battery is None else battery,
           "tape_forward_cm": "" if fwd is None else fwd,
           "tape_left_cm": "" if left is None else left,
           "tape_return_err_cm": "" if fwd is None else round(math.hypot(fwd, left), 2),
           "notes": notes, "slam_pose_updates": len(slam)}
    if slam:
        xy = sorted(v[0] for v in slam)
        yaw = sorted(v[1] for v in slam)
        row["slam_xy_std_cm"] = round(100 * xy[len(xy) // 2], 2)
        row["slam_yaw_std_deg"] = round(math.degrees(yaw[len(yaw) // 2]), 2)
        sx, sy, st = slam_last
        row.update({"slam_forward_cm": round(100 * sx, 2), "slam_left_cm": round(100 * sy, 2),
                    "slam_turn_deg": round(math.degrees(st), 2),
                    "slam_err_cm": "" if fwd is None else round(math.hypot(100 * sx - fwd, 100 * sy - left), 2)})
        row["slam_last_update_s_before_end"] = round(slam_age, 1)
        print(f"slam_toolbox's last position: forward {100 * sx:.1f} cm, left {100 * sy:.1f} cm, "
              f"turn {math.degrees(st):.1f} deg, sent {slam_age:.1f} s before the end of the run")
        print(f"slam_toolbox: {len(slam)} position updates, median uncertainty "
              f"{row['slam_xy_std_cm']} cm and {row['slam_yaw_std_deg']} deg")
    else:
        print("slam_toolbox: NO position updates during the run")
    print(f"\n{'':14}{'forward cm':>11}{'left cm':>9}{'turn deg':>9}{'error vs tape cm':>18}")
    if fwd is not None:
        print(f"{'tape':14}{fwd:>11.1f}{left:>9.1f}{'':>9}{'':>18}")
    for key in SOURCES:
        f, l, t = change(start[key], end[key])
        err = None if fwd is None else math.hypot(100 * f - fwd, 100 * l - left)
        row.update({f"{key}_forward_cm": round(100 * f, 2), f"{key}_left_cm": round(100 * l, 2),
                    f"{key}_turn_deg": round(math.degrees(t), 2),
                    f"{key}_err_cm": "" if err is None else round(err, 2)})
        err_text = "" if err is None else f"{err:.1f}"
        print(f"{key:14}{100 * f:>11.1f}{100 * l:>9.1f}{math.degrees(t):>9.1f}{err_text:>18}")
    if args.tape_later:
        print(f"\nRun {run} saved without tape numbers. Add them with:\n"
              f"  python3 set_tape.py --run {run} --forward <cm> --left <cm>")

    # An older file may lack newer columns: rewrite it with the full header first
    # (old rows get those columns empty; no value changes), then append.
    if os.path.exists(args.csv):
        with open(args.csv, newline="") as fh:
            reader = csv.DictReader(fh)
            old_fields, old_rows = reader.fieldnames, list(reader)
        if old_fields != COLUMNS:
            with open(args.csv, "w", newline="") as fh:
                out = csv.DictWriter(fh, fieldnames=COLUMNS, extrasaction="ignore")
                out.writeheader()
                out.writerows(old_rows)
    new = not os.path.exists(args.csv)
    with open(args.csv, "a", newline="") as fh:
        out = csv.DictWriter(fh, fieldnames=COLUMNS)
        if new:
            out.writeheader()
        out.writerow(row)
    print(f"\nRun {run} saved to {args.csv}")


if __name__ == "__main__":
    main()
