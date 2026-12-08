#!/usr/bin/env python3
"""Fit the wheel feed-forward on the floor, with the robot loaded, and apply it live.

Claude-written, 2026-11-22. Needs pico_fusion built 2026-11-22 or later (an 8-value message on
/pico/imu/std sets the wheel tuning). Run in the ros2 container with the car on the floor and
about 0.3 m free ahead AND behind; the robot moves forward then back at each speed.

    python3 ff_fit.py                 # measure, fit, print the new constants (PID restored after)
    python3 ff_fit.py --apply         # ... and send the fitted constants to the car (live, not saved)

How: PID off (kp = ki = kd = 0), feed-forward and ramp on, so each commanded speed v gives a
known duty per wheel: duty = min_duty + (1 - min_duty) * v / max_speed (wheel_control.c).
The steady speed s each wheel really reaches is measured from /pico/wheel_ticks (0.2 s window).
Per wheel, a line s = k * (duty - b) is fitted; b is that wheel's breakaway duty. The firmware
uses one min_duty for both wheels: it is set at the lower breakaway (the code warns that a
min_duty above the real breakaway makes the wheel limit-cycle), and each wheel's max_speed is
then the least-squares value for that min_duty.
"""
from __future__ import annotations

import argparse
import csv
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, Int32MultiArray

DIAMETER, CPR = 0.0659, 4320.0
M_PER_COUNT = math.pi * DIAMETER / CPR
# The car's tuning: sent for the measurement (gains zeroed) and sent back afterwards. Keep it equal
# to wheel_control.c (values of 2026-11-29, all-metal gear motors); until then this held the
# lifted-wheel values 0.513 / 0.493, so a run without --apply left the car on those.
DEFAULT = {"kp": 3.0, "ki": 20.0, "kd": 0.05, "max_l": 0.503, "max_r": 0.466, "min_duty": 0.028}
SPEEDS = [0.02, 0.04, 0.07, 0.10, 0.14, 0.18]     # m/s commanded (feed-forward only)
RUN_S, SETTLE_S, WINDOW_S = 1.4, 0.6, 0.2


class Node:
    def __init__(self):
        rclpy.init()
        self.n = rclpy.create_node("ff_fit")
        self.hist = []
        self.n.create_subscription(Int32MultiArray, "/pico/wheel_ticks", self.on_ticks, qos_profile_sensor_data)
        self.cmd = self.n.create_publisher(Twist, "/pico/cmd_vel", qos_profile_sensor_data)
        self.tune = self.n.create_publisher(Float32MultiArray, "/pico/imu/std", 10)

    def on_ticks(self, m):
        if len(m.data) >= 2:
            self.hist.append((time.monotonic(), m.data[0], m.data[1]))
            self.hist = self.hist[-200:]

    def spin(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            rclpy.spin_once(self.n, timeout_sec=0.01)

    def send_tuning(self, kp, ki, kd, ff, ramp, max_l, max_r, min_duty):
        msg = Float32MultiArray()
        msg.data = [float(x) for x in (kp, ki, kd, ff, ramp, max_l, max_r, min_duty)]
        for _ in range(3):                        # best to repeat: the topic is reliable but cheap
            self.tune.publish(msg)
            self.spin(0.1)

    def drive(self, v, seconds):
        """Drive at v for seconds; return the mean wheel speeds over the last part (m/s)."""
        t0 = time.monotonic()
        nxt = t0
        while time.monotonic() - t0 < seconds:
            if time.monotonic() >= nxt:
                m = Twist()
                m.linear.x = float(v)
                self.cmd.publish(m)
                nxt += 0.05
            rclpy.spin_once(self.n, timeout_sec=0.01)
        sel = [h for h in self.hist if h[0] >= t0 + SETTLE_S]
        if len(sel) < 3:
            return float("nan"), float("nan")
        dt = sel[-1][0] - sel[0][0]
        return ((sel[-1][1] - sel[0][1]) * M_PER_COUNT / dt, (sel[-1][2] - sel[0][2]) * M_PER_COUNT / dt)

    def stop(self, seconds=0.8):
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            self.cmd.publish(Twist())
            self.spin(0.05)


def fit_line(duty, speed):
    """speed = k * (duty - b), least squares over the points that moved. Returns (k, b)."""
    pts = [(d, s) for d, s in zip(duty, speed) if s > 0.005]
    n = len(pts)
    if n < 2:
        raise ValueError("fewer than two moving points")
    mx = sum(d for d, _ in pts) / n
    my = sum(s for _, s in pts) / n
    sxx = sum((d - mx) ** 2 for d, _ in pts)
    sxy = sum((d - mx) * (s - my) for d, s in pts)
    k = sxy / sxx
    return k, mx - my / k


def max_speed_for(min_duty, duty, speed):
    """Least-squares feed-forward scale M for a given min_duty: (duty - b0) = (1 - b0) s / M."""
    pts = [(d, s) for d, s in zip(duty, speed) if s > 0.005]
    return (1 - min_duty) * sum(s * s for _, s in pts) / sum(s * (d - min_duty) for d, s in pts)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--apply", action="store_true", help="send the fitted constants to the car")
    ap.add_argument("--out", default="/tmp/ff_fit.csv")
    a = ap.parse_args()
    node = Node()
    t_wait = time.monotonic()
    while not node.hist and time.monotonic() - t_wait < 6:   # discovery can take a few seconds
        node.spin(0.2)
    if not node.hist:
        raise SystemExit("no /pico/wheel_ticks: is the car connected?")
    d = DEFAULT
    rows = []
    try:
        node.send_tuning(0, 0, 0, 1, 1, d["max_l"], d["max_r"], d["min_duty"])   # feed-forward only
        for v in SPEEDS:
            for sign in (1, -1):
                sl, sr = node.drive(sign * v, RUN_S)
                node.stop()
                duty_l = d["min_duty"] + (1 - d["min_duty"]) * v / d["max_l"]
                duty_r = d["min_duty"] + (1 - d["min_duty"]) * v / d["max_r"]
                rows.append({"v_cmd": sign * v, "duty_l": duty_l, "duty_r": duty_r,
                             "speed_l": abs(sl), "speed_r": abs(sr), "dir": "fwd" if sign > 0 else "back"})
                print(f"v {sign * v:+.2f}: duty L {duty_l:.3f} R {duty_r:.3f} -> speed L {sl:+.3f} R {sr:+.3f} m/s")
    finally:
        node.stop()
        node.send_tuning(d["kp"], d["ki"], d["kd"], 1, 1, d["max_l"], d["max_r"], d["min_duty"])  # PID back on
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    print("\nFit per wheel (forward and backward pooled): speed = k * (duty - breakaway)")
    fits = {}
    for side, dk, sk in (("left", "duty_l", "speed_l"), ("right", "duty_r", "speed_r")):
        k, b = fit_line([r[dk] for r in rows], [r[sk] for r in rows])
        fits[side] = (k, b)
        print(f"  {side:5s}: k {k:.3f} m/s per unit duty, breakaway duty {b:.3f}")
    min_duty = max(0.02, min(fits["left"][1], fits["right"][1]))
    new_l = max_speed_for(min_duty, [r["duty_l"] for r in rows], [r["speed_l"] for r in rows])
    new_r = max_speed_for(min_duty, [r["duty_r"] for r in rows], [r["speed_r"] for r in rows])
    print(f"\nNew constants (was MIN_DUTY {d['min_duty']}, MAX L {d['max_l']}, R {d['max_r']}):")
    print(f"  MIN_DUTY {min_duty:.3f}   MAX_WHEEL_SPEED_LEFT_MPS {new_l:.3f}   MAX_WHEEL_SPEED_RIGHT_MPS {new_r:.3f}")
    if a.apply:
        node.send_tuning(d["kp"], d["ki"], d["kd"], 1, 1, new_l, new_r, min_duty)
        print("applied live (PID gains unchanged); reflash with these values to keep them")
    print(f"samples in {a.out}")
    node.n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
