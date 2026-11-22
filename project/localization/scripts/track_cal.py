#!/usr/bin/env python3
"""Calibrate the effective track width from turns in place, with the IMU heading as reference.

Claude-written, 2026-11-22. Run in the ros2 container, car on the floor (it turns on the spot,
no forward room needed), micro-ROS agent connected.

    python3 track_cal.py [--turns 4] [--rate 0.8] [--angle 180]

For each turn (left, right, left, right ...): the wheels' travel difference over the whole turn
(stop included, so the coast counts) and the BNO055's heading change give
    track = (d_right - d_left) / delta_heading.
The mean over the turns, left and right pooled, is the track to use in the odometry
(localization.launch.py wheel_separation) and the firmware (WHEEL_SEPARATION_M). The current
value is 0.1338 m (UMBmark-style calibration of 2026-10-27, before the pen stage was added).
"""
from __future__ import annotations

import argparse
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray

M_PER_COUNT = math.pi * 0.0659 / 4320.0
CURRENT_TRACK = 0.1327


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--turns", type=int, default=4)
    ap.add_argument("--rate", type=float, default=0.8, help="rad/s")
    ap.add_argument("--angle", type=float, default=180.0, help="deg per turn (by time)")
    a = ap.parse_args()
    rclpy.init()
    n = rclpy.create_node("track_cal")
    st = {"ticks": None, "yaw": None, "unwrapped": 0.0}

    def on_imu(m):
        y = yaw_of(m.orientation)
        if st["yaw"] is not None:
            st["unwrapped"] += math.remainder(y - st["yaw"], 2 * math.pi)
        st["yaw"] = y

    n.create_subscription(Int32MultiArray, "/pico/wheel_ticks",
                          lambda m: st.__setitem__("ticks", (m.data[0], m.data[1])) if len(m.data) >= 2 else None,
                          qos_profile_sensor_data)
    n.create_subscription(Imu, "/pico/imu/data", on_imu, qos_profile_sensor_data)
    pub = n.create_publisher(Twist, "/pico/cmd_vel", qos_profile_sensor_data)

    def spin(s, w=None):
        t0 = time.monotonic()
        nxt = t0
        while time.monotonic() - t0 < s:
            if w is not None and time.monotonic() >= nxt:
                m = Twist()
                m.angular.z = float(w)
                pub.publish(m)
                nxt += 0.05
            rclpy.spin_once(n, timeout_sec=0.01)

    t_wait = time.monotonic()
    while (st["ticks"] is None or st["yaw"] is None) and time.monotonic() - t_wait < 6:
        spin(0.2)
    if st["ticks"] is None or st["yaw"] is None:
        raise SystemExit("no /pico/wheel_ticks or /pico/imu/data")
    results = []
    try:
        for k in range(a.turns):
            sign = 1 if k % 2 == 0 else -1
            spin(1.0, 0.0)                                   # settle, stopped
            l0, r0 = st["ticks"]
            h0 = st["unwrapped"]
            spin(math.radians(a.angle) / a.rate, sign * a.rate)
            spin(1.5, 0.0)                                   # stop and let it coast to rest
            l1, r1 = st["ticks"]
            dh = st["unwrapped"] - h0
            dl, dr = (l1 - l0) * M_PER_COUNT, (r1 - r0) * M_PER_COUNT
            track = (dr - dl) / dh
            results.append((sign, math.degrees(dh), dl, dr, track))
            print(f"turn {k + 1} {'left ' if sign > 0 else 'right'}: IMU {math.degrees(dh):+7.1f} deg, "
                  f"wheels L {dl:+.3f} R {dr:+.3f} m -> track {track:.4f} m "
                  f"(wheels alone would say {math.degrees((dr - dl) / CURRENT_TRACK):+.1f} deg)")
    finally:
        spin(0.3, 0.0)
    tracks = [r[4] for r in results]
    print(f"\ntrack: mean {statistics.mean(tracks):.4f} m, spread {max(tracks) - min(tracks):.4f} m "
          f"(left {statistics.mean([r[4] for r in results if r[0] > 0]):.4f}, "
          f"right {statistics.mean([r[4] for r in results if r[0] < 0]):.4f}); current {CURRENT_TRACK}")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
