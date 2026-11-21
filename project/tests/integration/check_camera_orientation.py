#!/usr/bin/env python3
"""Checks the simulated downward camera's image orientation against W4's sim calibration.

Claude-written, 2026-11-21 (W7 integration). Run in the sim container with the sim, the
system launch (mode:=sim) and the perception launch running, after a line has been drawn
along +x (for example "/mark L1" on paper_test), with nothing else moving the robot.

What it does: backs the robot up 6 cm along the line, turns it 10 deg to the left in place,
then reads /line_check/detail. If W4's assumption holds (image top = robot front, image
right = robot right, not mirrored), the ink seen by the camera is the drawn line, so its
offset and angle from the planned line are near zero and its map point lies on the line.
A left-right mirror would show the line at about twice the turn angle (20 deg) and off to
the wrong side. It also saves one raw frame as a PGM for the record.

    python3 check_camera_orientation.py --line-y 0.45 --out <folder>
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__("w7_camera_orientation_check")
        self.cmd = self.create_publisher(Twist, "/pico/cmd_vel", qos_profile_sensor_data)
        self.truth = None
        self.details: list[dict] = []
        self.image = None
        self.create_subscription(Odometry, "/sim/ground_truth", self.on_truth, qos_profile_sensor_data)
        self.create_subscription(String, "/line_check/detail", self.on_detail, 10)
        self.create_subscription(Image, "/camera/down/image", self.on_image, qos_profile_sensor_data)

    def on_truth(self, m: Odometry) -> None:
        p = m.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_detail(self, m: String) -> None:
        self.details.append(json.loads(m.data))

    def on_image(self, m: Image) -> None:
        self.image = m

    def spin_for(self, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, v: float, w: float, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end:
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.cmd.publish(t)
            self.spin_for(0.05)
        self.cmd.publish(Twist())
        self.spin_for(1.0)


def save_pgm(msg: Image, path: str) -> None:
    ch = {"mono8": 1, "rgb8": 3, "bgr8": 3}.get(msg.encoding, 1)
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch).mean(axis=2).astype(np.uint8)
    with open(path, "wb") as f:
        f.write(f"P5 {msg.width} {msg.height} 255\n".encode() + a.tobytes())


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--line-y", type=float, default=0.45, help="y of the drawn line along +x (m)")
    ap.add_argument("--turn-deg", type=float, default=10.0)
    ap.add_argument("--out", default=".")
    args = ap.parse_args()
    rclpy.init()
    n = Check()
    n.spin_for(2.0)
    before = n.truth
    n.drive(-0.03, 0.0, 2.0)                                      # back 6 cm along the line
    n.drive(0.0, math.radians(args.turn_deg) / 2.0, 2.0)          # turn left in place
    n.details.clear()
    n.spin_for(3.0)
    after = n.truth
    seen = [d for d in n.details if d.get("present")]
    os.makedirs(args.out, exist_ok=True)
    if n.image is not None:
        save_pgm(n.image, os.path.join(args.out, "camera_frame_turned.pgm"))
    offs = [d["offset_mm"] for d in seen if d.get("offset_mm") is not None]
    angs = [d["angle_deg"] for d in seen if d.get("angle_deg") is not None]
    inks = [d["ink_xy"] for d in seen if d.get("ink_xy")]
    res = {"truth_before": before, "truth_after": after, "turn_deg_true": None if not (before and after)
           else math.degrees(after[2] - before[2]), "frames": len(n.details), "frames_with_ink": len(seen),
           "offset_mm_median": float(np.median(offs)) if offs else None,
           "angle_deg_median": float(np.median(angs)) if angs else None,
           "ink_y_minus_line_mm_median": (float(np.median([p[1] for p in inks])) - args.line_y) * 1000 if inks else None,
           "reference": seen[0].get("reference") if seen else None}
    res["orientation_ok"] = bool(seen and angs and abs(res["angle_deg_median"]) < 3.0
                                 and abs(res["ink_y_minus_line_mm_median"]) < 3.0)
    with open(os.path.join(args.out, "camera_orientation.json"), "w") as f:
        json.dump(res, f, indent=2)
    print(json.dumps(res, indent=2))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
