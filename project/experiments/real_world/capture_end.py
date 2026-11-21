#!/usr/bin/env python3
"""After a line: record the localizer's pen-tip end point (AC-5) into the run folder.

Claude-written, 2026-11-21. Run right after the line is Done, before anything touches the
sheet, with the system still up (start_run.sh does it when the agent exits). Reads one
/odometry/global pose and /localization/health, puts the pen tip at the CAD offset
(project/sim/robot/cad_offsets.yaml, pen_tip x, y), and writes
<run>/estimate/end_estimate.json. enter_line.py rule/photo use it when --est-end is not given.

    python3 capture_end.py --run $RUN
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import session_log  # noqa: E402

OFFSETS = os.path.join(session_log.REPO, "project", "sim", "robot", "cad_offsets.yaml")


def pen_offset(path: str = OFFSETS) -> tuple[float, float]:
    """pen_tip x, y from cad_offsets.yaml (read without a yaml package)."""
    x = y = None
    inside = False
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("pen_tip:"):
                inside = True
                continue
            if inside and line.strip() and not line.startswith(" "):
                break
            if inside:
                key = line.split("#")[0].strip()
                if key.startswith("x:"):
                    x = float(key[2:])
                elif key.startswith("y:"):
                    y = float(key[2:])
    if x is None or y is None:
        raise ValueError(f"pen_tip x/y not found in {path}")
    return x, y


def pen_tip(x: float, y: float, yaw: float, offset: tuple[float, float]) -> tuple[float, float]:
    ox, oy = offset
    return (x + math.cos(yaw) * ox - math.sin(yaw) * oy, y + math.sin(yaw) * ox + math.cos(yaw) * oy)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--run", required=True)
    ap.add_argument("--timeout", type=float, default=5.0)
    a = ap.parse_args()

    import rclpy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("capture_end")
    got = {}
    node.create_subscription(Odometry, "/odometry/global", lambda m: got.__setitem__("odom", m), 10)
    node.create_subscription(String, "/localization/health", lambda m: got.__setitem__("health", m.data), 10)
    t0 = time.time()
    while ("odom" not in got or "health" not in got) and time.time() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if "odom" not in got:
        sys.exit("no /odometry/global: is the system launch still running?")

    p, q = got["odom"].pose.pose.position, got["odom"].pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    tip = pen_tip(p.x, p.y, yaw, pen_offset())
    health = json.loads(got["health"]) if "health" in got else {}
    rec = {"t": datetime.now(timezone.utc).isoformat(timespec="seconds"),
           "pose": {"x": round(p.x, 4), "y": round(p.y, 4), "yaw_deg": round(math.degrees(yaw), 2)},
           "pen_tip": [round(tip[0], 4), round(tip[1], 4)],
           "corrections": health.get("corrections"), "sigma_xy_m": health.get("sigma_xy_m"),
           "sigma_xy_dead_reckoning_m": health.get("sigma_xy_dead_reckoning_m")}
    os.makedirs(os.path.join(a.run, "estimate"), exist_ok=True)
    with open(os.path.join(a.run, "estimate", "end_estimate.json"), "w") as fh:
        json.dump(rec, fh, indent=1)
    print(json.dumps(rec))
    print(f"for enter_line.py: --est-end {tip[0]:.3f},{tip[1]:.3f} (used automatically if omitted)")
    try:
        session_log.log("end_estimate", {"run": os.path.basename(a.run.rstrip('/')), **rec})
    except SystemExit:
        pass


if __name__ == "__main__":
    main()
