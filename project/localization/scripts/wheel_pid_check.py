#!/usr/bin/env python3
"""Drive a short scripted test and report how well the wheel speed loop (Pico PID) follows
its commands, and how the EKF (sensor fusion) compares with the wheels and the IMU.

Claude-written, 2026-11-22. Run in the ros2 container with the car on the floor (about
0.4 m of free space ahead), the micro-ROS agent connected, and localization.launch.py
running (wheel odometry + EKF). The robot moves: keep a hand near it.

    python3 wheel_pid_check.py [--out /tmp/wheel_pid_check.csv]

Sequence (/pico/cmd_vel at 20 Hz): 0.10 m/s straight 2 s, stop, 0.05 m/s (drawing speed)
2 s, stop, turn left 1.0 rad/s 1.57 s, stop, turn right 1.57 s, stop. About 0.30 m forward
and back to the start heading. Ctrl+C stops the robot at once.

Wheel speed comes from /pico/wheel_ticks (counts, 50 Hz) with the calibrated diameter, averaged
over 0.2 s of arrival time (messages arrive in Wi-Fi bursts, so per-message speeds are noise), and is
compared with the firmware's own setpoint: v -/+ w * track / 2, ramped at 0.5 m/s^2 per
wheel (wheel_control.c MAX_ACCEL_MPS2).
"""
from __future__ import annotations

import argparse
import csv
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray

DIAMETER, TRACK, CPR = 0.0659, 0.1327, 4320.0    # calibrated (CALIBRATION.md, wheel_control.c)
M_PER_COUNT = math.pi * DIAMETER / CPR
RAMP = 0.5                                        # m/s^2 per wheel, firmware setpoint ramp
WINDOW_S = 0.2                                    # speed averaging window (arrival time)
SEQUENCE = [("settle", 0.0, 0.0, 1.0), ("fwd_0.10", 0.10, 0.0, 2.0), ("stop1", 0.0, 0.0, 1.0),
            ("fwd_0.05", 0.05, 0.0, 2.0), ("stop2", 0.0, 0.0, 1.0),
            ("turn_left", 0.0, 1.0, 1.5708), ("stop3", 0.0, 0.0, 1.0),
            ("turn_right", 0.0, -1.0, 1.5708), ("stop4", 0.0, 0.0, 1.2)]


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder:
    def __init__(self, node):
        self.rows, self.ticks, self.cmd = [], None, (0.0, 0.0, "settle")
        self.hist = []                                # (t, left count, right count)
        self.wheel = self.ekf = self.imu = None
        node.create_subscription(Int32MultiArray, "/pico/wheel_ticks", self.on_ticks, qos_profile_sensor_data)
        node.create_subscription(Odometry, "/wheel/odom", lambda m: setattr(self, "wheel", m), 10)
        node.create_subscription(Odometry, "/odometry/filtered", lambda m: setattr(self, "ekf", m), 10)
        node.create_subscription(Imu, "/pico/imu/data", lambda m: setattr(self, "imu", m), qos_profile_sensor_data)

    def on_ticks(self, msg):
        t = time.monotonic()
        if len(msg.data) < 2:
            return
        self.hist.append((t, msg.data[0], msg.data[1]))
        while len(self.hist) > 2 and t - self.hist[1][0] >= WINDOW_S:
            self.hist.pop(0)
        if self.ticks is not None:
            t0, l0, r0 = self.hist[0]
            dt = t - t0
            if dt >= WINDOW_S / 2:
                row = {"t": t, "phase": self.cmd[2], "cmd_v": self.cmd[0], "cmd_w": self.cmd[1],
                       "left_mps": (msg.data[0] - l0) * M_PER_COUNT / dt,
                       "right_mps": (msg.data[1] - r0) * M_PER_COUNT / dt,
                       "left_m": msg.data[0] * M_PER_COUNT, "right_m": msg.data[1] * M_PER_COUNT}
                for name, od in (("wheel", self.wheel), ("ekf", self.ekf)):
                    if od is not None:
                        row[f"{name}_x"] = od.pose.pose.position.x
                        row[f"{name}_y"] = od.pose.pose.position.y
                        row[f"{name}_yaw"] = yaw_of(od.pose.pose.orientation)
                        row[f"{name}_w"] = od.twist.twist.angular.z
                if self.imu is not None:
                    row["imu_yaw"] = yaw_of(self.imu.orientation)
                    row["imu_w"] = self.imu.angular_velocity.z
                self.rows.append(row)
        self.ticks = (t, msg.data[0], msg.data[1])


def setpoints(rows):
    """The firmware's ramped wheel setpoints for each row (left, right)."""
    sl = sr = 0.0
    out, last_t = [], None
    for r in rows:
        dt = 0.02 if last_t is None else r["t"] - last_t
        last_t = r["t"]
        tl = r["cmd_v"] - r["cmd_w"] * TRACK / 2
        tr = r["cmd_v"] + r["cmd_w"] * TRACK / 2
        sl += max(-RAMP * dt, min(RAMP * dt, tl - sl))
        sr += max(-RAMP * dt, min(RAMP * dt, tr - sr))
        out.append((sl, sr))
    return out


def report(rows):
    sp = setpoints(rows)
    print(f"\n{len(rows)} samples. Wheel speed loop (m/s), steady state = last 1.0 s of each move:")
    print(f"{'phase':11s} {'side':5s} {'target':>7s} {'mean':>7s} {'err %':>6s} {'ripple':>7s} "
          f"{'rise90 s':>8s} {'overshoot':>9s} {'distance cmd/meas':>18s}")
    for phase in ("fwd_0.10", "fwd_0.05", "turn_left", "turn_right"):
        idx = [i for i, r in enumerate(rows) if r["phase"] == phase]
        if not idx:
            continue
        t_start, t_end = rows[idx[0]]["t"], rows[idx[-1]]["t"]
        for side, key, k in (("left", "left_mps", 0), ("right", "right_mps", 1)):
            target = rows[idx[-1]]["cmd_v"] + (-1 if k == 0 else 1) * rows[idx[-1]]["cmd_w"] * TRACK / 2
            steady = [rows[i][key] for i in idx if rows[i]["t"] >= t_end - 1.0]
            mean = sum(steady) / len(steady)
            ripple = (sum((s - mean) ** 2 for s in steady) / len(steady)) ** 0.5
            rise = next((rows[i]["t"] - t_start for i in idx if abs(rows[i][key]) >= 0.9 * abs(target)), float("nan"))
            peak = max((rows[i][key] * math.copysign(1, target) for i in idx), default=0.0)
            over = max(0.0, peak - abs(target)) / abs(target) * 100
            after = [i for i, r in enumerate(rows) if t_end < r["t"] < t_end + 1.0]   # coast included
            j0, j1 = max(idx[0] - 1, 0), (after[-1] if after else idx[-1])
            dist = rows[j1][key[:-3] + "m"] - rows[j0][key[:-3] + "m"]
            print(f"{phase:11s} {side:5s} {target:7.3f} {mean:7.3f} {100 * (mean - target) / target:6.1f} "
                  f"{ripple:7.4f} {rise:8.2f} {over:8.0f}%  {target * (t_end - t_start):+.3f}/{dist:+.3f} m")
    # tracking error against the ramped setpoint over the whole run
    errs = [abs(r["left_mps"] - s[0]) + abs(r["right_mps"] - s[1]) for r, s in zip(rows, sp)]
    print(f"mean |speed - ramped setpoint| per wheel: {sum(errs) / len(errs) / 2:.4f} m/s")

    last = rows[-1]
    first = rows[0]
    print("\nSensor fusion, end pose relative to this test's start (forward, left, heading):")
    for name in ("wheel", "ekf"):
        if f"{name}_x" in last and f"{name}_x" in first:
            # The estimates keep running between tests: express the end in the start's frame.
            dx, dy = last[name + "_x"] - first[name + "_x"], last[name + "_y"] - first[name + "_y"]
            c, s0 = math.cos(first[name + "_yaw"]), math.sin(first[name + "_yaw"])
            dyaw = math.degrees(math.remainder(last[name + "_yaw"] - first[name + "_yaw"], 2 * math.pi))
            print(f"  {name:6s} forward {c * dx + s0 * dy:+.3f} m  left {-s0 * dx + c * dy:+.3f} m  "
                  f"heading {dyaw:+6.1f} deg")
    if "imu_yaw" in last and "imu_yaw" in rows[0]:
        d = math.degrees(math.remainder(last["imu_yaw"] - rows[0]["imu_yaw"], 2 * math.pi))
        print(f"  imu    yaw change {d:+6.1f} deg (BNO055 fused heading)")
    for phase in ("turn_left", "turn_right"):
        sel = [r for r in rows if r["phase"] == phase and "imu_yaw" in r and "wheel_yaw" in r and "ekf_yaw" in r]
        if len(sel) > 2:
            def turned(key):
                return math.degrees(math.remainder(sel[-1][key] - sel[0][key], 2 * math.pi))
            print(f"  {phase:10s} turned: wheels {turned('wheel_yaw'):+6.1f}  imu {turned('imu_yaw'):+6.1f}  "
                  f"ekf {turned('ekf_yaw'):+6.1f} deg (commanded {math.degrees(1.5708):+.0f}, the robot coasts a little)")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default="/tmp/wheel_pid_check.csv")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("wheel_pid_check")
    rec = Recorder(node)
    pub = node.create_publisher(Twist, "/pico/cmd_vel", qos_profile_sensor_data)

    def send(v, w):
        m = Twist()
        m.linear.x, m.angular.z = float(v), float(w)
        pub.publish(m)

    t_wait = time.monotonic()
    while rec.ticks is None and time.monotonic() - t_wait < 5:
        rclpy.spin_once(node, timeout_sec=0.05)
    if rec.ticks is None:
        raise SystemExit("no /pico/wheel_ticks: is the car connected?")
    try:
        for phase, v, w, dur in SEQUENCE:
            rec.cmd = (v, w, phase)
            t0 = time.monotonic()
            next_pub = t0
            while time.monotonic() - t0 < dur:
                if time.monotonic() >= next_pub:
                    send(v, w)
                    next_pub += 0.05
                rclpy.spin_once(node, timeout_sec=0.01)
    finally:
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.02)
    if rec.rows:
        keys = sorted({k for r in rec.rows for k in r})
        with open(a.out, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rec.rows)
        report(rec.rows)
        print(f"\nsamples in {a.out}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
