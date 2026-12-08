#!/usr/bin/env python3
"""Run the RPLIDAR node over the Pico's TCP bridge and restart it when /scan goes silent.

Claude-written, 2026-11-26. On the real car the Slamtec driver does not reconnect by itself:
when the Pico reboots or the TCP stream breaks, /scan stops for good and the safety stop
holds the car. This starts rplidar_node (flip_x_axis:=true: on this car the stock driver's
0 deg points backward), watches /scan, and restarts the node after SILENT_S without a scan.

In the ros2 container, instead of the plain `ros2 run rplidar_ros rplidar_node ...`:
    python3 lidar_watchdog.py --ip $PICO_IP
Ctrl+C stops the watchdog and the node.
"""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SILENT_S = 8.0      # no scan for this long: restart the driver (ordinary Wi-Fi stalls of 1-2 s
                    # recover by themselves; a restart costs 6-12 s, so 3 s made things worse)
GRACE_S = 12.0      # time a fresh driver gets to connect and spin the lidar up


def driver_cmd(ip: str, port: int) -> list[str]:
    return ["ros2", "run", "rplidar_ros", "rplidar_node", "--ros-args",
            "-p", "channel_type:=tcp", "-p", f"tcp_ip:={ip}", "-p", f"tcp_port:={port}",
            "-p", "frame_id:=laser", "-p", "scan_mode:=Standard", "-p", "flip_x_axis:=true"]


def start(cmd: list[str]) -> subprocess.Popen:
    # own process group: `ros2 run` forks the real driver, and a hung driver must go too,
    # or it keeps the Pico's single TCP client slot and the new driver cannot connect
    return subprocess.Popen(cmd, start_new_session=True)


def stop(proc: subprocess.Popen) -> None:
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        pass
    except ProcessLookupError:
        return
    try:
        os.killpg(proc.pid, signal.SIGKILL)    # anything left in the group, frozen or not
    except ProcessLookupError:
        pass
    proc.wait()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ip", required=True, help="the Pico's IP address (PICO_IP)")
    ap.add_argument("--port", type=int, default=20108)
    args = ap.parse_args()

    rclpy.init()
    node = Node("lidar_watchdog")
    last = {"t": None}
    node.create_subscription(LaserScan, "/scan", lambda _m: last.__setitem__("t", time.monotonic()),
                             qos_profile_sensor_data)
    restarts = 0
    proc = start(driver_cmd(args.ip, args.port))
    started = time.monotonic()
    node.get_logger().info(f"rplidar_node started (pid {proc.pid}) for {args.ip}:{args.port}")
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.monotonic()
            heard = last["t"] is not None and last["t"] > started
            silent = now - (last["t"] if heard else started)
            exited = proc.poll() is not None
            if exited or (silent > (SILENT_S if heard else GRACE_S)):
                why = f"driver exited ({proc.returncode})" if exited else f"no /scan for {silent:.1f} s"
                restarts += 1
                node.get_logger().warn(f"{why}: restarting rplidar_node (restart {restarts})")
                stop(proc)
                time.sleep(1.0)
                proc = start(driver_cmd(args.ip, args.port))
                started = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        stop(proc)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
