#!/usr/bin/env python3
"""Localizer node: /scan matched to the drawing -> map -> odom and /odometry/global (LC-1..LC-5).

Claude-written (2026-11-20). Wraps navigation.localizer.GlobalLocalizer.

Subscribes  /scan                   sensor_msgs/LaserScan   (matcher:=icp)
            /amcl_pose              PoseWithCovarianceStamped (matcher:=amcl, fallback, D6)
            /odometry/filtered      nav_msgs/Odometry       odom EKF (wheels + IMU)
Publishes   /odometry/global        nav_msgs/Odometry       map pose of base_link + covariance
            /localization/health    std_msgs/String JSON, 5 Hz: state (initializing / refused /
                                    ok / stale / lost), last_update_age_s, sigma_xy_m, quality, ...
            /localization/events    std_msgs/String JSON: every rejected update with its reason,
                                    and the start-up result
            TF map -> odom
Service     /localization/initialize std_srvs/Trigger: redo LC-2 (robot must stand still)

Start-up (LC-2): waits for init_scans scans while the robot stands still, refines
the mission's dock pose from them, and refuses with the reason if the match is not
confident. Until then /odometry/global is not published, so nothing can drive.

    python3 localizer_node.py --ros-args -p mission:=/workspace/maps/paper_test/mission.json
"""
from __future__ import annotations

import json
import math
import sys
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # project/

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

from navigation.api import active_mission_path  # noqa: E402
from navigation.geometry import segments_array  # noqa: E402
from navigation.icp import scan_to_points  # noqa: E402
from navigation.localizer import GlobalLocalizer, LocalizerParams, OdomBuffer  # noqa: E402
from navigation.mission import load_mission  # noqa: E402
from navigation.robot import load_geometry  # noqa: E402
from navigation.ros_io import yaw_of  # noqa: E402


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class LocalizerNode(Node):
    def __init__(self) -> None:
        super().__init__("drawing_localizer")
        geo = load_geometry()
        self.declare_parameter("mission", str(active_mission_path()))
        self.declare_parameter("matcher", "icp")              # icp | amcl
        self.declare_parameter("laser_x", geo.laser[0])
        self.declare_parameter("laser_y", geo.laser[1])
        self.declare_parameter("laser_yaw", geo.laser[2])
        self.declare_parameter("gate_xy_m", 0.15)
        self.declare_parameter("gate_yaw_deg", 10.0)
        self.declare_parameter("init_scans", 10)
        self.declare_parameter("still_speed", 0.005)          # m/s: "standing still" for LC-2
        self.declare_parameter("deskew", True)
        g = lambda n: self.get_parameter(n).value   # noqa: E731
        self.mission = load_mission(g("mission"))
        self.laser = (float(g("laser_x")), float(g("laser_y")), float(g("laser_yaw")))
        params = LocalizerParams(gate_xy_m=float(g("gate_xy_m")), gate_yaw_deg=float(g("gate_yaw_deg")),
                                 init_scans=int(g("init_scans")))
        self.loc = GlobalLocalizer(segments_array(self.mission.map_segments()), params)
        self.matcher = str(g("matcher"))
        self.still_speed = float(g("still_speed"))
        self.deskew = bool(g("deskew"))
        self.buf = OdomBuffer()
        self.init_scans: deque = deque(maxlen=params.init_scans)
        self.loc.state = "initializing"

        self.odom_pub = self.create_publisher(Odometry, "/odometry/global", 10)
        self.health_pub = self.create_publisher(String, "/localization/health", 10)
        self.event_pub = self.create_publisher(String, "/localization/events", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, "/odometry/filtered", self.on_odom, 50)
        if self.matcher == "amcl":
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_service(Trigger, "/localization/initialize", self.on_init_srv)
        self.create_timer(0.2, self.publish_health)
        self.create_timer(0.05, self.publish_tf)
        self.get_logger().info(f"Localizer ({self.matcher}) on '{self.mission.plan}' "
                               f"({len(self.mission.map_segments())} map segments), laser {self.laser}, "
                               f"geometry from {geo.source}")

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, d: dict) -> None:
        self.event_pub.publish(String(data=json.dumps(d)))

    # ----- inputs ---------------------------------------------------------------
    def on_odom(self, m: Odometry) -> None:
        p = m.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        t = stamp_s(m.header.stamp)
        self.buf.add(t, pose, (m.twist.twist.linear.x, m.twist.twist.angular.z))
        out = self.loc.global_pose(pose)
        if out is None or self.loc.state in ("initializing", "refused"):
            return
        (x, y, th), P = out
        o = Odometry()
        o.header.stamp = m.header.stamp
        o.header.frame_id = "map"
        o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        cov = [0.0] * 36
        for (i, j), v in np.ndenumerate(P):
            cov[[0, 1, 5][i] * 6 + [0, 1, 5][j]] = float(v)
        cov[14] = cov[21] = cov[28] = 1e6
        o.pose.covariance = cov
        o.twist = m.twist
        self.odom_pub.publish(o)

    def on_scan(self, m: LaserScan) -> None:
        t = stamp_s(m.header.stamp)
        latest = self.buf.latest()
        if latest is None:
            return
        twist = latest[2] if self.deskew else (0.0, 0.0)
        pts = scan_to_points(m.ranges, m.angle_min, m.angle_increment, self.laser,
                             max(m.range_min, 0.12), m.range_max,
                             time_increment=m.time_increment if self.deskew else 0.0, twist=twist)
        moving = abs(latest[2][0]) > self.still_speed or abs(latest[2][1]) > 0.02
        if self.loc.state == "initializing":
            if moving:
                self.init_scans.clear()
                return
            self.init_scans.append(pts)
            if len(self.init_scans) == self.init_scans.maxlen:
                if self.matcher == "amcl":
                    # fallback: start at the dock; AMCL (given the same initial pose)
                    # corrects it through the same gate
                    self.loc.set_pose(self.mission.dock, latest[1], t, sigma_xy=0.02, sigma_yaw_deg=2.0)
                    self.event({"event": "initialize", "ok": True, "reason": "amcl mode: dock pose"})
                else:
                    self.initialize()
            return
        if self.matcher != "icp" or self.loc.x is None:
            self.init_scans.append(pts)       # kept for a re-initialization while standing still
            return
        odom = self.buf.at(t)
        if odom is None:
            return
        d = self.loc.update(pts, odom, t)
        if not d["accepted"]:
            self.get_logger().warn(f"lidar update rejected: {d['reason']}", throttle_duration_sec=1.0)
            self.event({"event": "rejected", **d})
        if not moving:
            self.init_scans.append(pts)

    def on_amcl(self, m: PoseWithCovarianceStamped) -> None:
        """Fallback matcher (D6): AMCL's pose goes through the same gate and filter."""
        if self.loc.x is None:
            return
        t = stamp_s(m.header.stamp)
        odom = self.buf.at(t)
        if odom is None:
            return
        p = m.pose.pose
        c = m.pose.covariance
        cov = np.array([[c[0], c[1], c[5]], [c[6], c[7], c[11]], [c[30], c[31], c[35]]])
        d = self.loc.fuse((p.position.x, p.position.y, yaw_of(p.orientation)), cov, True, "", odom, t,
                          {"source": "amcl"})
        if not d["accepted"]:
            self.event({"event": "rejected", **d})

    def initialize(self) -> None:
        latest = self.buf.latest()
        res = self.loc.initialize(list(self.init_scans), self.mission.dock, latest[1], self.now_s())
        self.init_scans.clear()
        self.event({"event": "initialize", "ok": res.ok, "reason": res.reason,
                    "pose": res.pose, "sigma_xy_m": res.sigma_xy_m})
        if res.ok:
            self.get_logger().info(f"Start pose matched to the drawing: ({res.pose[0]:.3f}, "
                                   f"{res.pose[1]:.3f}, {math.degrees(res.pose[2]):.1f} deg), "
                                   f"sigma {res.sigma_xy_m * 1000:.1f} mm")
        else:
            self.get_logger().error(f"Localization REFUSED to start: {res.reason}")

    def on_init_srv(self, _req, resp):
        if len(self.init_scans) < self.loc.p.init_scans or self.buf.latest() is None:
            resp.success = False
            resp.message = (f"need {self.loc.p.init_scans} scans taken while the robot stands still; "
                            f"have {len(self.init_scans)}")
            return resp
        self.initialize()
        resp.success = self.loc.state == "ok"
        resp.message = "ok" if resp.success else self.loc.refusal
        return resp

    # ----- outputs ------------------------------------------------------------
    def publish_health(self) -> None:
        h = self.loc.health(self.now_s())
        h["matcher"] = self.matcher
        if self.loc.state == "initializing":
            h["state"] = "initializing"
            h["init_scans"] = len(self.init_scans)
        self.health_pub.publish(String(data=json.dumps(h)))

    def publish_tf(self) -> None:
        mo = self.loc.map_to_odom()
        if mo is None or self.loc.state in ("initializing", "refused"):
            return
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y = mo[0], mo[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(mo[2] / 2), math.cos(mo[2] / 2)
        self.tf.sendTransform(t)


def main() -> None:
    rclpy.init()
    node = LocalizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
