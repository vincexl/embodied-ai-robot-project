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
from sim_interfaces.srv import InsertObject, LidarDropout, RemoveObject
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import Int32, Int32MultiArray, String

RUN_DIR = sys.argv[1] if len(sys.argv) > 1 else "/tmp/sim_smoke"
WORLD = sys.argv[2] if len(sys.argv) > 2 else "paper_test"
DOCK = (0.22, 0.62)        # maps/paper_test/mission.json
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))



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
        self.image: Image | None = None
        self.create_subscription(Image, "/camera/down/image", self.on_image, sd)
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self.on_status, reliable)
        self.create_subscription(Odometry, "/sim/ground_truth", lambda m: setattr(self, "gt", m), sd)
        self.create_subscription(Odometry, "/odometry/filtered", lambda m: setattr(self, "ekf", m), 10)
        self.create_subscription(Odometry, "/wheel/odom", lambda m: setattr(self, "wheel", m), 10)
        self.create_subscription(String, "/sim/objects", lambda m: setattr(self, "objects", m.data), latched)
        self.cmd_pub = self.create_publisher(Twist, "/pico/cmd_vel", sd)
        self.pen_pub = self.create_publisher(Int32, "/pico/pen/cmd", reliable)
        self.insert = self.create_client(InsertObject, "/sim/insert_object")
        self.remove = self.create_client(RemoveObject, "/sim/remove_object")
        self.dropout = self.create_client(LidarDropout, "/sim/lidar_dropout")
        self.scan_times: list[float] = []

    def bump(self, key: str) -> None:
        self.counts[key] += 1

    def on_scan(self, msg: LaserScan) -> None:
        self.scan = msg
        self.scan_times.append(time.time())
        self.bump("scan")

    def on_image(self, msg: Image) -> None:
        self.image = msg
        self.bump("image")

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
        has_tsim = len(rows) > 2 and rows[0][-1] == "t_sim" and float(rows[-1][-1]) > 0
        self.check(len(rows) > 100 and span > 0.4 and has_tsim, "pen_trace_file",
                   f"{len(rows) - 1} points, x span {span:.3f} m, columns {rows[0] if rows else None}")
        first = list(csv.reader(open(os.path.join(RUN_DIR, "ground_truth.csv"))))[1]
        self.check(math.dist((float(first[2]), float(first[3])), DOCK) < 0.02, "spawn_at_dock",
                   f"first ground-truth pose ({first[2]}, {first[3]}) vs dock {DOCK}")
        self.spin_for(3.0)                         # ink is added to Gazebo once a second
        self.ink_in_image()
        gt_rows = sum(1 for _ in open(os.path.join(RUN_DIR, "ground_truth.csv")))
        self.check(gt_rows > 500, "ground_truth_file", f"{gt_rows - 1} rows")

    def ink_in_image(self) -> None:
        """The downward camera, 12 cm behind the pen, now sits over the fresh line: dark
        pixels must form a band through the image (SM-5). Saves the frame as a PGM."""
        img = self.image
        if img is None or img.encoding not in ("rgb8", "bgr8"):
            self.check(False, "camera_sees_ink", f"no rgb image ({img.encoding if img else None})")
            return
        w, h, data = img.width, img.height, bytes(img.data)
        gray = [sum(data[(r * w + c) * 3:(r * w + c) * 3 + 3]) // 3 for r in range(h) for c in range(w)]
        with open(os.path.join(RUN_DIR, "camera_down_after_line.pgm"), "wb") as f:
            f.write(f"P5 {w} {h} 255 ".encode() + bytes(gray))
        dark_rows = sum(1 for r in range(h) if min(gray[r * w:(r + 1) * w]) < 80)
        bright = sorted(gray)[len(gray) // 2]
        self.check(dark_rows > 0.8 * h and bright > 150, "camera_sees_ink",
                   f"{dark_rows}/{h} image rows contain ink, median brightness {bright}")

    def objects_test(self) -> None:
        # a box 0.4 m ahead of the robot: the lidar must see it
        gx, gy = self.gt_xy()
        req = InsertObject.Request(kind="box", id="smoke_box", x=gx + 0.5, y=gy, yaw=0.3,
                                   size_x=0.2, size_y=0.2, size_z=0.3)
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
        # standing person 0.45 m ahead: the lidar must see its legs
        req = InsertObject.Request(kind="person", id="smoke_person", x=gx + 0.55, y=gy, yaw=0.0)
        res = self.call(self.insert, req)
        self.spin_for(2.0)
        front = self.front_range()
        self.check(res is not None and res.success and "smoke_person" in self.objects and front < 0.7,
                   "insert_person", f"{res.message if res else 'no reply'}; front range {front:.2f} m")
        res = self.call(self.remove, RemoveObject.Request(id="smoke_person"))
        self.spin_for(2.0)
        self.check(res is not None and res.success and "smoke_person" not in self.objects
                   and self.front_range() > 0.7, "remove_person",
                   f"{res.message if res else 'no reply'}; front range {self.front_range():.2f} m")
        # walking person through the contract service (walk_to_x, walk_to_y)
        req = InsertObject.Request(kind="person", id="smoke_walker", x=gx + 0.6, y=gy - 0.4, yaw=0.0,
                                   walk_to_x=gx + 0.6, walk_to_y=gy + 0.4)
        res = self.call(self.insert, req)
        seen = []
        for _ in range(8):
            self.spin_for(0.5)
            seen.append(round(self.min_range_ahead(), 2))
        moved = max(seen) - min(seen) > 0.05 if seen else False
        listed = [o for o in json.loads(self.objects) if o["id"] == "smoke_walker"]
        self.check(res is not None and res.success and min(seen) < 1.0 and moved
                   and listed and listed[0]["path"] is not None, "walking_person",
                   f"{res.message if res else 'no reply'}; nearest return ahead over 4 s: {seen}; "
                   f"path {listed[0]['path'] if listed else None}")
        rows = [r for r in csv.reader(open(os.path.join(RUN_DIR, "objects.csv"))) if r[1] == "smoke_walker"]
        ys = [float(r[3]) for r in rows]
        ts = [float(r[0]) for r in rows]
        rate = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
        self.check(len(rows) > 20 and 8.0 < rate < 12.0 and max(ys) - min(ys) > 0.3, "walker_truth_log",
                   f"{len(rows)} rows at {rate:.1f} Hz (sim time), y from {min(ys):.2f} to {max(ys):.2f}")
        res = self.call(self.remove, RemoveObject.Request(id="smoke_walker"))
        self.check(res is not None and res.success, "remove_walking_person", res.message if res else "no reply")

    def lidar_dropout(self) -> None:
        """S5 hook: /sim/lidar_dropout stops /scan for the requested time."""
        self.spin_for(1.0)
        res = self.call(self.dropout, LidarDropout.Request(duration_s=2.0))
        t0 = time.time()
        self.scan_times.clear()
        self.spin_for(3.5)
        gap_scans = [t - t0 for t in self.scan_times]
        first = gap_scans[0] if gap_scans else math.inf
        self.check(res is not None and res.success and 1.7 < first < 2.6 and len(gap_scans) >= 5,
                   "lidar_dropout", f"{res.message if res else 'no reply'}; first scan after "
                   f"{first:.2f} s, {len(gap_scans)} scans in 3.5 s")

    def min_range_ahead(self) -> float:
        """Nearest return within +-60 degrees of straight ahead."""
        if not self.scan:
            return math.inf
        mid = len(self.scan.ranges) // 2
        return min(self.scan.ranges[mid - 120:mid + 121])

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
    node.lidar_dropout()
    failed = [r for r in node.results if not r[0]]
    print(f"SUMMARY {len(node.results) - len(failed)} passed, {len(failed)} failed", flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
