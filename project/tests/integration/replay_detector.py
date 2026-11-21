#!/usr/bin/env python3
"""Replays a run's bag (/scan, /odometry/global) through W4's object detector, offline.

Claude-written, 2026-11-21 (W7 integration). Prints, per track, when it was created, when it
became "moving" and the centroid speeds that did it, to explain why a static box was reported
as a person in a live run. /job/path is not in the bag, so the corridor is the default one.

    python3 replay_detector.py <run folder> [--speed 0.15 --window 3]
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "perception"))
from perception_lib.geometry import Pose2D, load_mission  # noqa: E402
from perception_lib.objects import DetectorConfig, UnexpectedObjectDetector  # noqa: E402
from perception_lib.offsets import load_offsets  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--speed", type=float, default=None)
    ap.add_argument("--window", type=int, default=None)
    args = ap.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=os.path.join(args.run, "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    cfg = DetectorConfig()
    if args.speed is not None:
        cfg.moving_speed_mps = args.speed
    if args.window is not None:
        cfg.moving_window_scans = args.window
    off = load_offsets()
    det = UnexpectedObjectDetector(load_mission(os.path.join(args.run, "mission.json")), off.lidar, off.footprint, cfg)
    pose, pose_t, turn = None, None, 0.0
    seen_moving: set[str] = set()
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in ("/scan", "/odometry/global"):
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == "/odometry/global":
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            pose, pose_t = Pose2D(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw), t
            turn = msg.twist.twist.angular.z
            continue
        out = det.process_scan(t, np.asarray(msg.ranges), msg.angle_min, msg.angle_increment, pose, pose_t,
                               None, turn)
        for tr in det.tracks:
            if tr.moving and tr.id not in seen_moving:
                seen_moving.add(tr.id)
                h = list(tr.history)[-cfg.moving_window_scans:]
                sp = float(np.hypot(*(h[-1][1] - h[0][1]))) / max(h[-1][0] - h[0][0], 1e-3)
                print(f"t={t:.2f} track {tr.id} became moving: centroid {np.round(tr.cluster.centroid, 3)}, "
                      f"speed {sp:.2f} m/s, hits {tr.hits}, points {len(tr.cluster.points)}, "
                      f"robot ({pose.x:.3f}, {pose.y:.3f}, {math.degrees(pose.yaw):.0f} deg), turning {turn:.2f} rad/s")
        if out.objects:
            print(f"t={t:.2f} reported {[(o['id'], o['moving'], o['x'], o['y']) for o in out.objects]}")
            break


if __name__ == "__main__":
    main()
