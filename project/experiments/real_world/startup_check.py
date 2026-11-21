#!/usr/bin/env python3
"""Start-up check (RW-5) on the real car, measured and logged instead of read by eye.

Claude-written, 2026-11-21. Run in the ros2 container with the car, the micro-ROS agent, the
lidar node and the system launch up. Listens for a few seconds, then checks:

    one micro-ROS session    exactly one node named pico_fusion
    /scan                    >= 8 Hz          /pico/imu/data, /pico/wheel_ticks  >= 40 Hz
    /camera/down/image       >= 2 Hz (skip with --no-camera)
    /pico/drive/status       battery > 11.5 V, pen state not 4 (not homed) or 5 (fault)
    /localization/health     state "ok"; corrections "on" or "off" as --corrections says

Prints a table, appends it to the session log, and with --run also writes
<run>/checks/startup.json. Exit code 0 = all passed, 1 = something failed.

    python3 startup_check.py [--run $RUN] [--corrections on|off] [--seconds 5]
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import session_log  # noqa: E402

MIN_HZ = {"/scan": 8.0, "/pico/imu/data": 40.0, "/pico/wheel_ticks": 40.0, "/camera/down/image": 2.0}
MIN_BATTERY_MV = 11500
PEN_BAD = {4: "not homed", 5: "fault"}
PICO_NODE = "pico_fusion"


def evaluate(rates: dict, nodes: list[str], status: list | None, health: dict | None,
             corrections: str, camera: bool = True) -> list[dict]:
    """Turn the measurements into check rows: name, value, expect, passed."""
    rows = []
    n_pico = sum(1 for n in nodes if n == PICO_NODE)
    rows.append({"check": "one micro-ROS session", "value": n_pico, "expect": 1, "passed": n_pico == 1})
    for topic, lo in MIN_HZ.items():
        if topic == "/camera/down/image" and not camera:
            continue
        hz = rates.get(topic, 0.0)
        rows.append({"check": f"{topic} rate", "value": round(hz, 1), "expect": f">= {lo} Hz", "passed": hz >= lo})
    if status is None or len(status) < 3:
        rows.append({"check": "/pico/drive/status", "value": None, "expect": "received", "passed": False})
    else:
        mv, pen = int(status[1]), int(status[2])
        rows.append({"check": "battery", "value": round(mv / 1000, 2), "expect": f"> {MIN_BATTERY_MV / 1000} V",
                     "passed": mv > MIN_BATTERY_MV})
        rows.append({"check": "pen state", "value": PEN_BAD.get(pen, pen), "expect": "homed, no fault",
                     "passed": pen not in PEN_BAD})
    if health is None:
        rows.append({"check": "localization health", "value": None, "expect": "received", "passed": False})
    else:
        rows.append({"check": "localization state", "value": health.get("state"), "expect": "ok",
                     "passed": health.get("state") == "ok"})
        got = health.get("corrections", "on")
        rows.append({"check": "lidar corrections", "value": got, "expect": corrections, "passed": got == corrections})
    return rows


def measure(seconds: float, camera: bool) -> tuple[dict, list[str], list | None, dict | None]:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as sd
    from sensor_msgs.msg import Image, Imu, LaserScan
    from std_msgs.msg import Int32MultiArray, String

    rclpy.init()
    node = rclpy.create_node("startup_check")
    counts = {t: 0 for t in MIN_HZ}
    last = {"status": None, "health": None}

    def counter(topic):
        def cb(_msg):
            counts[topic] += 1
        return cb

    node.create_subscription(LaserScan, "/scan", counter("/scan"), sd)
    node.create_subscription(Imu, "/pico/imu/data", counter("/pico/imu/data"), sd)
    node.create_subscription(Int32MultiArray, "/pico/wheel_ticks", counter("/pico/wheel_ticks"), sd)
    if camera:
        node.create_subscription(Image, "/camera/down/image", counter("/camera/down/image"), sd)
    node.create_subscription(Int32MultiArray, "/pico/drive/status",
                             lambda m: last.__setitem__("status", list(m.data)), sd)
    node.create_subscription(String, "/localization/health",
                             lambda m: last.__setitem__("health", json.loads(m.data)), 10)
    time.sleep(1.0)                    # discovery
    for t in counts:
        counts[t] = 0
    t0 = time.time()
    while time.time() - t0 < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    dt = time.time() - t0
    nodes = [n for n, _ns in node.get_node_names_and_namespaces()]
    node.destroy_node()
    rclpy.shutdown()
    return {t: c / dt for t, c in counts.items()}, nodes, last["status"], last["health"]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--run", default=None, help="run folder: also write <run>/checks/startup.json")
    ap.add_argument("--corrections", choices=["on", "off"], default=None,
                    help="expected localization mode (default: from <run>/run.json, else on)")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--no-camera", action="store_true")
    a = ap.parse_args()
    corrections = a.corrections
    if corrections is None and a.run and os.path.exists(os.path.join(a.run, "run.json")):
        with open(os.path.join(a.run, "run.json")) as fh:
            corrections = "off" if json.load(fh).get("localization") == "odom" else "on"
    corrections = corrections or "on"

    rates, nodes, status, health = measure(a.seconds, not a.no_camera)
    rows = evaluate(rates, nodes, status, health, corrections, camera=not a.no_camera)
    ok = all(r["passed"] for r in rows)
    for r in rows:
        print(f"[{'ok ' if r['passed'] else 'BAD'}] {r['check']:26s} {str(r['value']):>10s}   expect {r['expect']}")
    print("start-up check", "PASSED" if ok else "FAILED")
    rec = {"run": os.path.basename(a.run) if a.run else None, "rows": rows, "passed": ok,
           "health": health, "drive_status": status}
    try:
        session_log.log("startup_check", rec)
    except SystemExit:
        print("(no session folder: run session_log.py start to log this)")
    if a.run:
        os.makedirs(os.path.join(a.run, "checks"), exist_ok=True)
        with open(os.path.join(a.run, "checks", "startup.json"), "w") as fh:
            json.dump(rec, fh, indent=1)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
