#!/usr/bin/env python3
"""ROS smoke test for system.launch.py: stub car sensors in, check the outputs.

Claude-written (2026-11-20). Not collected by pytest (needs ROS and the launch running).
The robot stands still at the dock of the mission. This script publishes:
  /scan               ray-cast from sim2d at the true pose (10 Hz, 720 bins)
  /pico/wheel_ticks   constant counts (50 Hz)     -> odometry_node -> EKF
  /pico/imu/data      identity orientation (50 Hz) -> EKF
  /pico/drive/status  [0, 12000, 0, 0] (1 Hz)
and checks: /localization/health reaches "ok"; /odometry/global is near the true
pose; /job/plan_json has a plan; /nav/execute_line is refused while /safety/stop
has never been published (the detector is "not running"). Prints PASS/FAIL lines.

    ROS_DOMAIN_ID=13 ros2 launch .../system.launch.py mode:=real executor:=true &
    python3 stub_ros_smoke.py
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Imu, LaserScan  # noqa: E402
from std_msgs.msg import Int32MultiArray, String  # noqa: E402

from navigation.api import active_mission_path  # noqa: E402
from navigation.mission import load_mission  # noqa: E402
from navigation.robot import load_geometry  # noqa: E402
from navigation.sim2d import ANGLE_INC, ANGLE_MIN, N_BINS, Sim2D, SimParams  # noqa: E402


class Stub(Node):
    def __init__(self, mission_path: str) -> None:
        super().__init__("stub_car")
        self.m = load_mission(mission_path)
        d = self.m.dock
        self.true = (d[0] + 0.02, d[1] - 0.01, d[2] + math.radians(1.5))
        self.sim = Sim2D(self.m, load_geometry(), SimParams(range_sigma=0.01), start=self.true)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.tick_pub = self.create_publisher(Int32MultiArray, "/pico/wheel_ticks", qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, "/pico/imu/data", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(Int32MultiArray, "/pico/drive/status", 10)
        self.exec_pub = self.create_publisher(String, "/nav/execute_line", 10)
        self.health = self.glob = self.plan = self.result = None
        self.create_subscription(String, "/localization/health", lambda m: setattr(self, "health", json.loads(m.data)), 10)
        self.create_subscription(Odometry, "/odometry/global", lambda m: setattr(self, "glob", m), 10)
        from navigation.ros_io import LATCHED
        self.create_subscription(String, "/job/plan_json", lambda m: setattr(self, "plan", json.loads(m.data)), LATCHED)
        self.create_subscription(String, "/nav/result", lambda m: setattr(self, "result", json.loads(m.data)), 10)
        self.events = []
        self.create_subscription(String, "/localization/events", lambda m: self.events.append(json.loads(m.data)), 50)
        from std_srvs.srv import Trigger
        self.inject = self.create_client(Trigger, "/localization/inject_false_update")
        self.create_timer(0.1, self.pub_scan)
        self.create_timer(0.02, self.pub_50hz)
        self.create_timer(1.0, lambda: self.status_pub.publish(Int32MultiArray(data=[0, 12000, 0, 0])))

    def pub_scan(self) -> None:
        r = self.sim.scan()
        s = LaserScan()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = "laser"
        s.angle_min, s.angle_increment = ANGLE_MIN, ANGLE_INC
        s.angle_max = ANGLE_MIN + ANGLE_INC * (N_BINS - 1)
        s.time_increment, s.scan_time = 0.1 / N_BINS, 0.1
        s.range_min, s.range_max = 0.12, 12.0
        s.ranges = [float(v) if math.isfinite(v) else float("inf") for v in r]
        self.scan_pub.publish(s)

    def pub_50hz(self) -> None:
        self.tick_pub.publish(Int32MultiArray(data=[1000, 1000]))
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = "imu_link"
        imu.orientation.w = 1.0
        imu.orientation_covariance[0] = imu.orientation_covariance[4] = imu.orientation_covariance[8] = 1e-4
        imu.angular_velocity_covariance[8] = 4e-4
        self.imu_pub.publish(imu)


def main() -> int:
    rclpy.init()
    node = Stub(str(active_mission_path()))
    ok = True

    def spin_until(cond, timeout):
        end = time.time() + timeout
        while time.time() < end and not cond():
            rclpy.spin_once(node, timeout_sec=0.05)
        return cond()

    def check(name, cond, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'} {name}: {detail}", flush=True)

    got = spin_until(lambda: node.health and node.health.get("state") == "ok", 25.0)
    check("LC-2 start-up match", got, node.health)
    spin_until(lambda: node.glob is not None, 5.0)
    if node.glob is not None:
        p = node.glob.pose.pose.position
        err = math.dist((p.x, p.y), node.true[:2])
        check("/odometry/global near the true pose", err < 0.01,
              f"({p.x:.4f}, {p.y:.4f}) vs {node.true[:2]}: {err * 1000:.1f} mm; cov xx {node.glob.pose.covariance[0]:.2e}")
    else:
        check("/odometry/global published", False, "nothing received")
    spin_until(lambda: node.health and node.health.get("accepted", 0) > 20, 5.0)
    check("LC-4 updates keep coming", node.health.get("accepted", 0) > 20 and node.health["last_update_age_s"] < 0.3,
          {k: node.health.get(k) for k in ("accepted", "rejected", "last_update_age_s", "sigma_xy_m")})
    spin_until(lambda: node.plan is not None, 10.0)
    check("/job/plan_json", node.plan is not None and node.plan.get("order"),
          None if node.plan is None else {"order": node.plan["order"], "unplannable": node.plan["unplannable"]})
    ups = [e for e in node.events if e.get("event") == "update"]
    check("/localization/events has every update", len(ups) > 10 and "dx" in ups[-1] and "residual_m" in ups[-1],
          ups[-1] if ups else None)
    import os
    run_dir = os.environ.get("SMOKE_RUN_DIR")
    if run_dir:
        path = os.path.join(run_dir, "estimate", "updates.csv")
        rows = open(path).read().splitlines() if os.path.exists(path) else []
        check("updates.csv written", len(rows) > 10 and rows[0].startswith("t,accepted,x,y,yaw,dx,dy,dyaw"),
              f"{len(rows)} lines; {rows[:2]}")
    from std_srvs.srv import Trigger
    fut = node.inject.call_async(Trigger.Request())
    spin_until(lambda: fut.done(), 5.0)
    expect_ok = os.environ.get("SMOKE_EXPECT_INJECT") == "1"
    r = fut.result() if fut.done() else None
    if expect_ok:
        check("S5 inject: 50 cm fix gated", r is not None and r.success and '"accepted": false' in r.message, r)
    else:
        check("inject refused outside sim mode", r is not None and not r.success, r)
    time.sleep(1.0)
    node.exec_pub.publish(String(data="L1"))
    spin_until(lambda: node.result is not None, 10.0)
    check("executor refuses without /safety/stop", node.result is not None and node.result["status"] == "refused"
          and "safety" in node.result["reason"], node.result)
    node.destroy_node()
    rclpy.try_shutdown()
    print("SMOKE", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
