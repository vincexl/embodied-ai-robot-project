#!/usr/bin/env python3
"""Headless Gazebo smoke test of the simulation (SM-1, SM-3..SM-9). Run by smoke_test.sh,
which starts the sim and the real odometry_node + EKF first.

Claude-written, 2026-11-20. Prints one line per check, "PASS name: detail" or
"FAIL name: detail", and exits 1 if any check failed.
"""

from __future__ import annotations

import csv
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from sim_interfaces.srv import InsertObject, RemoveObject
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Int32, Int32MultiArray, String

RUN_DIR = sys.argv[1] if len(sys.argv) > 1 else "/tmp/sim_smoke"


class Checker(Node):
    def __init__(self) -> None:
        super().__init__("sim_smoke_check")
        self.counts = {"scan": 0, "ticks": 0, "imu": 0, "image": 0}
        self.scan: LaserScan | None = None
        self.status: list[int] | None = None
        self.pen_states: list[int] = []
        self.gt: Odometry | None = None
        self.ekf: Odometry | None = None
        self.wheel: Odometry | None = None
        self.objects = "[]"
        self.results: list[tuple[bool, str, str]] = []
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sd = qos_profile_sensor_data
        self.create_subscription(LaserScan, "/scan", self.on_scan, sd)
        self.create_subscription(Int32MultiArray, "/pico/wheel_ticks", lambda m: self.bump("ticks"), sd)
        self.create_subscription(Imu, "/pico/imu/data", lambda m: self.bump("imu"), sd)
        self.create_subscription(Image, "/camera/down/image", lambda m: self.bump("image"), sd)
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self.on_status, reliable)
        self.create_subscription(Odometry, "/sim/ground_truth", lambda m: setattr(self, "gt", m), sd)
        self.create_subscription(Odometry, "/odometry/filtered", lambda m: setattr(self, "ekf", m), 10)
        self.create_subscription(Odometry, "/wheel/odom", lambda m: setattr(self, "wheel", m), 10)
        self.create_subscription(String, "/sim/objects", lambda m: setattr(self, "objects", m.data), latched)
        self.cmd_pub = self.create_publisher(Twist, "/pico/cmd_vel", sd)
        self.pen_pub = self.create_publisher(Int32, "/pico/pen/cmd", reliable)
        self.insert = self.create_client(InsertObject, "/sim/insert_object")
        self.remove = self.create_client(RemoveObject, "/sim/remove_object")

    def bump(self, key: str) -> None:
        self.counts[key] += 1

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg
        self.bump("scan")

    def on_status(self, msg: Int32MultiArray) -> None:
        self.status = list(msg.data)
        if not self.pen_states or self.pen_states[-1] != msg.data[2]:
            self.pen_states.append(int(msg.data[2]))

    # ----- helpers -----
    def spin_for(self, seconds: float, every=None) -> None:
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if every:
                every()

    def wait_for(self, cond, timeout: float) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return False

    def check(self, ok: bool, name: str, detail: str) -> None:
        self.results.append((ok, name, detail))
        print(f"{'PASS' if ok else 'FAIL'} {name}: {detail}", flush=True)

    def call(self, client, req, timeout: float = 20.0):
        if not client.wait_for_service(timeout_sec=10.0):
            return None
        fut = client.call_async(req)
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def pen(self, cmd: int) -> None:
        self.pen_pub.publish(Int32(data=cmd))

    def pen_state(self) -> int | None:
        return self.status[2] if self.status else None

    def gt_xy(self) -> tuple[float, float]:
        p = self.gt.pose.pose.position
        return p.x, p.y

    # ----- checks -----
    def rates(self) -> None:
        for k in self.counts:
            self.counts[k] = 0
        t0 = time.time()
        self.spin_for(10.0)
        dt = time.time() - t0
        r = {k: v / dt for k, v in self.counts.items()}
        bins = len(self.scan.ranges) if self.scan else 0
        self.check(8.0 <= r["scan"] <= 11.0 and bins == 720, "scan_10hz_720",
                   f"{r['scan']:.1f} Hz, {bins} bins, frame {self.scan.header.frame_id if self.scan else '-'}")
        if self.scan:
            finite = [x for x in self.scan.ranges if math.isfinite(x)]
            self.check(all(x >= 0.12 for x in finite) and len(finite) > 20, "scan_min_range",
                       f"{len(finite)} returns, min {min(finite) if finite else 0:.3f} m")
        self.check(45.0 <= r["ticks"] <= 52.0, "ticks_50hz", f"{r['ticks']:.1f} Hz")
        self.check(45.0 <= r["imu"] <= 52.0, "imu_50hz", f"{r['imu']:.1f} Hz")
        self.check(r["image"] > 3.0, "camera_down", f"{r['image']:.1f} Hz")
        st = self.status
        self.check(st is not None and st[1] == 12000 and st[2] == 0, "status_homed",
                   f"/pico/drive/status {st}")

    def pen_cycle(self) -> None:
        self.pen_states.clear()
        self.pen(1)
        ok_down = self.wait_for(lambda: self.pen_state() == 1, 3.0)
        seen = list(self.pen_states)
        self.pen(0)
        ok_up = self.wait_for(lambda: self.pen_state() == 0, 3.0)
        self.check(ok_down and ok_up and 2 in seen, "pen_cycle", f"states seen {self.pen_states}")
        # watchdog: one down command, no keep-alive -> up again after 2 s
        self.pen(1)
        self.wait_for(lambda: self.pen_state() == 1, 3.0)
        t0 = time.time()
        lifted = self.wait_for(lambda: self.pen_state() in (0, 2), 4.0)
        self.check(lifted and 1.6 < time.time() - t0 + 0.6 < 3.2, "pen_watchdog",
                   f"lifted {time.time() - t0 + 0.6:.1f} s after the down command")
        self.wait_for(lambda: self.pen_state() == 0, 3.0)

    def drive(self) -> None:
        """Drive 0.5 m with the pen down; compare wheel odometry and EKF to ground truth."""
        self.wait_for(lambda: self.gt is not None and self.ekf is not None, 10.0)
        if self.gt is None or self.ekf is None:
            self.check(False, "drive_0_5m", "no /sim/ground_truth or /odometry/filtered")
            return
        gx0, gy0 = self.gt_xy()
        e0 = self.ekf.pose.pose.position
        ex0, ey0 = e0.x, e0.y
        last_pen = [0.0]

        def keep_alive() -> None:
            if time.time() - last_pen[0] > 0.5:
                self.pen(1)
                last_pen[0] = time.time()
        self.pen(1)
        self.wait_for(lambda: self.pen_state() == 1, 3.0)
        cmd = Twist()
        cmd.linear.x = 0.15
        t0 = time.time()
        while time.time() - t0 < 30.0:
            self.cmd_pub.publish(cmd)
            self.spin_for(0.05, keep_alive)
            if math.dist(self.gt_xy(), (gx0, gy0)) >= 0.5:
                break
        self.cmd_pub.publish(Twist())
        self.spin_for(1.5, keep_alive)            # ramp down at 0.5 m/s^2 (no more commands)
        self.pen(0)
        self.spin_for(1.5)
        gx1, gy1 = self.gt_xy()
        e1 = self.ekf.pose.pose.position
        true_d = math.dist((gx1, gy1), (gx0, gy0))
        ekf_d = math.dist((e1.x, e1.y), (ex0, ey0))
        err = abs(ekf_d - true_d)
        self.check(0.45 < true_d < 0.65 and err < 0.02, "drive_0_5m_odometry",
                   f"true {true_d:.4f} m, EKF {ekf_d:.4f} m, error {err * 1000:.1f} mm "
                   f"(status {self.status})")
        trace = os.path.join(RUN_DIR, "pen_trace.csv")
        rows = list(csv.reader(open(trace))) if os.path.exists(trace) else []
        if len(rows) > 2:
            xs = [float(r[2]) for r in rows[1:]]
            span = max(xs) - min(xs)
        else:
            span = 0.0
        self.check(len(rows) > 100 and span > 0.4, "pen_trace_file",
                   f"{len(rows) - 1} points, x span {span:.3f} m")
        gt_rows = sum(1 for _ in open(os.path.join(RUN_DIR, "ground_truth.csv")))
        self.check(gt_rows > 500, "ground_truth_file", f"{gt_rows - 1} rows")

    def objects_test(self) -> None:
        # a box 0.4 m ahead of the robot: the lidar must see it
        gx, gy = self.gt_xy()
        req = InsertObject.Request(kind="box", id="smoke_box", x=gx + 0.5, y=gy, yaw=0.3,
                                   size_x=0.2, size_y=0.2, size_z=0.3,
                                   walk_to_x=math.nan, walk_to_y=math.nan)
        res = self.call(self.insert, req)
        self.spin_for(2.0)
        front = self.front_range()
        ok = res is not None and res.success and "smoke_box" in self.objects
        self.check(ok and front < 0.6, "insert_box",
                   f"{res.message if res else 'no reply'}; front range {front:.2f} m")
        res = self.call(self.remove, RemoveObject.Request(id="smoke_box"))
        self.spin_for(2.0)
        self.check(res is not None and res.success and self.front_range() > 0.6, "remove_box",
                   f"{res.message if res else 'no reply'}; front range {self.front_range():.2f} m")
        for name, wx, wy in (("smoke_stand", math.nan, math.nan), ("smoke_walk", gx + 0.6, gy + 0.6)):
            req = InsertObject.Request(kind="person", id=name, x=gx + 0.6, y=gy - 0.6, yaw=0.0,
                                       walk_to_x=wx, walk_to_y=wy)
            res = self.call(self.insert, req)
            self.spin_for(3.0)
            self.check(res is not None and res.success and name in self.objects, f"insert_{name}",
                       f"{res.message if res else 'no reply'}; objects {json.loads(self.objects)}")
            res = self.call(self.remove, RemoveObject.Request(id=name))
            self.spin_for(1.0)
            self.check(res is not None and res.success and name not in self.objects, f"remove_{name}",
                       res.message if res else "no reply")

    def front_range(self) -> float:
        """Nearest return within +-10 degrees of straight ahead (bin 360 = 0 rad)."""
        if not self.scan:
            return math.inf
        n = len(self.scan.ranges)
        mid = n // 2
        return min(self.scan.ranges[mid - 20:mid + 21])


def main() -> int:
    rclpy.init()
    node = Checker()
    node.wait_for(lambda: node.status is not None and node.status[2] == 0 and node.gt is not None, 60.0)
    node.rates()
    node.pen_cycle()
    node.drive()
    node.objects_test()
    failed = [r for r in node.results if not r[0]]
    print(f"SUMMARY {len(node.results) - len(failed)} passed, {len(failed)} failed", flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
