#!/usr/bin/env python3
"""Run-folder recorder: writes the contract topics W6 scores from into the NF-5 layout.

Claude-written, 2026-11-20.

  /odometry/global        -> estimate/pose.csv      (t, x, y, yaw; t from the message stamp)
  /pico/pen/cmd           -> events/pen_cmd.csv     (t, cmd)
  /objects/unexpected     -> events/objects.jsonl
  /line_check             -> events/line_check.jsonl
  --updates-topic         -> estimate/updates.csv   (t, accepted, dx, dy, dyaw); optional,
                             only if the localizer does not write that file itself (W3)

Times are the node clock: sim time in simulation (use_sim_time true, same clock
as W2's ground-truth logger), wall time on the real robot. Files are flushed
every second, so a killed run still leaves its data.

    python3 recorder_node.py --run <run folder> [--sim-time] [--updates-topic /localization/update]
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32, String


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, run: str, sim_time: bool, updates_topic: str | None):
        super().__init__("w6_run_recorder")
        if sim_time:
            self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.run = run
        self.files = {}
        self.pose = self._csv("estimate/pose.csv", ["t", "x", "y", "yaw"])
        self.pen = self._csv("events/pen_cmd.csv", ["t", "cmd"])
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        best = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, "/odometry/global", self.on_pose, best)
        self.create_subscription(Int32, "/pico/pen/cmd", self.on_pen, reliable)
        self.create_subscription(String, "/objects/unexpected", lambda m: self.on_json("events/objects.jsonl", m), 10)
        self.create_subscription(String, "/line_check", lambda m: self.on_json("events/line_check.jsonl", m), 10)
        if updates_topic:
            # INTEGRATION: assumed std_msgs/String JSON {"accepted": bool, "dx", "dy", "dyaw"}.
            self.upd = self._csv("estimate/updates.csv", ["t", "accepted", "dx", "dy", "dyaw"])
            self.create_subscription(String, updates_topic, self.on_update, 50)
        self.create_timer(1.0, self.flush)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _csv(self, rel: str, header: list):
        path = os.path.join(self.run, rel)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        fh = open(path, "w", newline="")
        w = csv.writer(fh)
        w.writerow(header)
        self.files[rel] = fh
        return w

    def on_pose(self, msg: Odometry) -> None:
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose
        self.pose.writerow([f"{st:.3f}", f"{p.position.x:.5f}", f"{p.position.y:.5f}", f"{yaw_of(p.orientation):.5f}"])

    def on_pen(self, msg: Int32) -> None:
        self.pen.writerow([f"{self.now():.3f}", msg.data])

    def on_json(self, rel: str, msg: String) -> None:
        if rel not in self.files:
            path = os.path.join(self.run, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            self.files[rel] = open(path, "a")
        try:
            body = json.loads(msg.data)
        except json.JSONDecodeError:
            body = {"raw": msg.data}
        self.files[rel].write(json.dumps({"t": round(self.now(), 3), "msg": body}) + "\n")

    def on_update(self, msg: String) -> None:
        d = json.loads(msg.data)
        self.upd.writerow([f"{self.now():.3f}", int(bool(d.get("accepted", True))),
                           d.get("dx", 0.0), d.get("dy", 0.0), d.get("dyaw", 0.0)])

    def flush(self) -> None:
        for fh in self.files.values():
            fh.flush()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True)
    ap.add_argument("--sim-time", action="store_true")
    ap.add_argument("--updates-topic", default=None)
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args.run, args.sim_time, args.updates_topic)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.flush()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
