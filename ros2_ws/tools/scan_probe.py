#!/usr/bin/env python3
"""scan_probe.py -- log lidar ranges at chosen bearings from /scan into a CSV.

Claude-written plumbing for the report experiments (SDK Node Companion, steps E2-E3).
It only measures and logs; the choice of distances, tolerances and tests is yours.

  Find the bearing of the nearest object (Ctrl+C to stop):
      python3 scan_probe.py --find
  Log 50 scans at one bearing, with the tape distance (step E2):
      python3 scan_probe.py --bearing 0 --tape 1.000 --label d100_p1
  Log two bearings at once, no tape (step E3, before/after a run):
      python3 scan_probe.py --bearing 0 90 --scans 20 --label run03_start

Bearings use the /scan message's convention (REP 103): degrees counter-clockwise
from the laser frame's +x axis, in (-180, 180]. For each scan the script takes the
median of the valid beams within +/- --window degrees of each bearing.
"""
import argparse
import csv
import datetime
import math
import os
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# two-sided 95 % Student-t critical values; for df not listed, the next lower df is used (conservative)
T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365, 8: 2.306,
       9: 2.262, 10: 2.228, 15: 2.131, 20: 2.086, 25: 2.060, 30: 2.042}
COLUMNS = ["wall_time", "label", "node", "tape_m", "bearing_deg", "window_deg",
           "scan_idx", "stamp_s", "range_m", "n_beams"]


def t95(df):
    if df < 1:
        return float("nan")
    if df > 30:
        return 1.96
    return T95[max(k for k in T95 if k <= df)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ScanProbe(Node):
    def __init__(self, args):
        super().__init__("scan_probe")
        self.args = args
        self.rows = []          # (scan_idx, stamp, {bearing: (median, n)})
        self.done = False
        self.seen = 0
        self.create_subscription(LaserScan, args.topic, self.on_scan, qos_profile_sensor_data)

    @staticmethod
    def beams(msg):
        for i, r in enumerate(msg.ranges):
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                yield wrap(msg.angle_min + i * msg.angle_increment), r

    def on_scan(self, msg):
        if self.done:
            return
        self.seen += 1
        if self.args.find:
            if self.seen % 5 == 0:   # about twice a second at 10 Hz
                near = min(self.beams(msg), key=lambda b: b[1], default=None)
                if near:
                    print(f"nearest return {near[1]:.3f} m at bearing {math.degrees(near[0]):+6.1f} deg", flush=True)
            return
        w = math.radians(self.args.window)
        per = {}
        valid = list(self.beams(msg))
        for b in self.args.bearing:
            c = math.radians(b)
            sel = [r for a, r in valid if abs(wrap(a - c)) <= w]
            per[b] = (statistics.median(sel) if sel else float("nan"), len(sel))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.rows.append((len(self.rows), stamp, per))
        if len(self.rows) >= self.args.scans:
            self.done = True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--find", action="store_true", help="print the bearing of the nearest return, until Ctrl+C")
    ap.add_argument("--bearing", type=float, nargs="+", default=[0.0], help="bearing(s) in degrees, /scan convention")
    ap.add_argument("--window", type=float, default=2.0, help="half-width in degrees around each bearing (default 2)")
    ap.add_argument("--scans", type=int, default=50, help="number of scans to log (default 50)")
    ap.add_argument("--tape", type=float, default=None, help="tape-measured distance in metres, if any")
    ap.add_argument("--label", default="", help="free text stored in every row, e.g. d100_p1 or run03_start")
    ap.add_argument("--node", default="rplidar_node", help="which driver published /scan (stored in every row)")
    ap.add_argument("--topic", default="/scan")
    ap.add_argument("--out", default="/workspace/lidar_results/lidar_range_log.csv")
    ap.add_argument("--timeout", type=float, default=None, help="seconds to wait (default: scans/5 + 10)")
    args = ap.parse_args()

    rclpy.init()
    node = ScanProbe(args)
    try:
        if args.find:
            print("Watching", args.topic, "- put the target in front of the lidar. Ctrl+C to stop.", flush=True)
            rclpy.spin(node)
            return
        limit = args.timeout if args.timeout is not None else args.scans / 5.0 + 10.0
        t0 = node.get_clock().now()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
            if (node.get_clock().now() - t0).nanoseconds * 1e-9 > limit:
                break
    except KeyboardInterrupt:
        pass
    finally:
        rows = node.rows
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if args.find:
        return
    if not rows:
        print(f"No scans received on {args.topic} in time. Is the lidar node running? (ros2 topic hz {args.topic})")
        raise SystemExit(1)
    if len(rows) < args.scans:
        print(f"WARNING: only {len(rows)} of {args.scans} scans arrived before the timeout.")

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    new = not os.path.exists(args.out)
    now = datetime.datetime.now().isoformat(timespec="seconds")
    with open(args.out, "a", newline="") as f:
        wr = csv.writer(f)
        if new:
            wr.writerow(COLUMNS)
        for idx, stamp, per in rows:
            for b, (r, n) in per.items():
                wr.writerow([now, args.label, args.node, "" if args.tape is None else f"{args.tape:.4f}",
                             f"{b:g}", f"{args.window:g}", idx, f"{stamp:.3f}",
                             "" if math.isnan(r) else f"{r:.4f}", n])

    print(f"label {args.label or '-'}: {len(rows)} scans appended to {args.out}")
    for b in args.bearing:
        vals = [per[b][0] for _, _, per in rows if not math.isnan(per[b][0])]
        empty = len(rows) - len(vals)
        line = f"  bearing {b:+6.1f} deg: "
        if len(vals) < 2:
            print(line + f"{len(vals)} valid scans, too few for statistics")
            continue
        m, sd = statistics.mean(vals), statistics.stdev(vals)
        half = t95(len(vals) - 1) * sd / math.sqrt(len(vals))
        line += f"n={len(vals)}  mean {m:.4f} m  SD {sd * 1000:.1f} mm  95% CI +/-{half * 1000:.1f} mm"
        if args.tape is not None:
            line += f"  bias (mean - tape) {(m - args.tape) * 1000:+.1f} mm"
        if empty:
            line += f"  [{empty} scans had no valid beam]"
        print(line)


if __name__ == "__main__":
    main()
