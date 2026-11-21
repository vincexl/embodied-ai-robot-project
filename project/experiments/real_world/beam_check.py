#!/usr/bin/env python3
"""Does the pen block the lidar? Pen up vs pen down, measured on /scan and logged.

Claude-written, 2026-11-21. In simulation the raised Sharpie (top ~0.102 m above the axle)
crosses the lidar scan plane (0.094 m, an older measurement) and hides ~7.5 deg straight
ahead; pen down clears it by ~1 mm. This measures the real car. Robot on the floor, motors
idle, a box about 0.3 m straight ahead of the lidar. The script only moves the pen:

    1. pen up, record 20 scans    2. pen down (re-sent every 0.5 s), record 20 scans
    3. pen up

It reports, for each pen state, how many bins within +-6 deg of straight ahead see the
box, and where the nearest return within 1 m is (to confirm the scan's 0 deg is forward).

    python3 beam_check.py [--half-width-deg 6] [--max-range 1.0]
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import session_log  # noqa: E402


def ahead_bins(ranges, angle_min: float, inc: float, half_width_deg: float, max_range: float) -> tuple[int, int]:
    """(bins that see something closer than max_range, bins in the window) around 0 rad."""
    idx = [i for i in range(len(ranges))
           if abs(math.remainder(angle_min + i * inc, 2 * math.pi)) <= math.radians(half_width_deg)]
    seen = sum(1 for i in idx if math.isfinite(ranges[i]) and ranges[i] <= max_range)
    return seen, len(idx)


def nearest_return(ranges, angle_min: float, inc: float, max_range: float) -> tuple[float, float] | None:
    """(range, angle in degrees) of the nearest finite return within max_range."""
    best = None
    for i, r in enumerate(ranges):
        if math.isfinite(r) and r <= max_range and (best is None or r < best[0]):
            best = (r, math.degrees(math.remainder(angle_min + i * inc, 2 * math.pi)))
    return best


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--half-width-deg", type=float, default=6.0)
    ap.add_argument("--max-range", type=float, default=1.0)
    ap.add_argument("--scans", type=int, default=20)
    a = ap.parse_args()

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Int32

    rclpy.init()
    node = rclpy.create_node("beam_check")
    scans: list = []
    node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
    pen = node.create_publisher(Int32, "/pico/pen/cmd", QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    def spin(seconds: float, hold_down: bool = False) -> None:
        t0 = last = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
            if hold_down and time.time() - last > 0.5:
                pen.publish(Int32(data=1))
                last = time.time()

    def record(hold_down: bool) -> dict:
        scans.clear()
        t0 = time.time()
        last = t0
        while len(scans) < a.scans and time.time() - t0 < 15:
            rclpy.spin_once(node, timeout_sec=0.05)
            if hold_down and time.time() - last > 0.5:
                pen.publish(Int32(data=1))
                last = time.time()
        if not scans:
            raise RuntimeError("no /scan received")
        seen = [ahead_bins(s.ranges, s.angle_min, s.angle_increment, a.half_width_deg, a.max_range) for s in scans]
        m = scans[-1]
        near = nearest_return(m.ranges, m.angle_min, m.angle_increment, a.max_range)
        return {"scans": len(scans), "bins_seen_mean": round(sum(s for s, _ in seen) / len(seen), 1),
                "bins_in_window": seen[0][1],
                "nearest_m": None if near is None else round(near[0], 3),
                "nearest_angle_deg": None if near is None else round(near[1], 1)}

    time.sleep(1.0)
    pen.publish(Int32(data=0))
    spin(1.5)
    up = record(False)
    pen.publish(Int32(data=1))
    spin(1.5, hold_down=True)
    down = record(True)
    pen.publish(Int32(data=0))
    spin(1.0)
    node.destroy_node()
    rclpy.shutdown()

    blocked_up = down["bins_seen_mean"] - up["bins_seen_mean"]
    print(f"pen up  : {up}\npen down: {down}")
    print(f"bins lost with the pen up: {blocked_up:.1f} of {up['bins_in_window']}")
    if up["nearest_angle_deg"] is not None and abs(up["nearest_angle_deg"]) > 30:
        print("WARNING: the nearest return is not straight ahead: is the box ahead, and is 0 deg forward?")
    passed = down["bins_seen_mean"] >= 0.8 * down["bins_in_window"]
    print("pen down leaves the view ahead clear" if passed else
          "PEN DOWN BLOCKS THE LIDAR AHEAD: fix the pen holder height before any run")
    session_log.log("beam_check", {"pen_up": up, "pen_down": down, "bins_lost_pen_up": round(blocked_up, 1),
                                   "passed": passed})


if __name__ == "__main__":
    main()
