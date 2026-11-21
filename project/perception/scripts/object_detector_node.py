#!/usr/bin/env python3
"""ROS 2 node: unexpected objects from the lidar, and the safety stop (SF-1..SF-4).

Claude-written (2026-11-20). Wraps perception_lib.objects.

Subscribes:
    /scan               sensor_msgs/LaserScan   (laser frame, 10 Hz)
    /odometry/global    nav_msgs/Odometry       (map = drawing frame)
    /job/path           nav_msgs/Path, latched  (W3's executor: map frame, base_link
                        path of the current move, empty when idle; without one
                        the corridor is straight ahead of the robot)
Publishes:
    /objects/unexpected std_msgs/String  JSON list per REQUIREMENTS 6.1, every scan
    /safety/stop        std_msgs/Bool    true = stop now; reliable + transient_local
                        (latched), sent on every change and at 5 Hz as a heartbeat
    /safety/status      std_msgs/String  JSON: stop, reason, person_clear_in_s, counts

Parameters: mission_path (job folder or mission.json), cad_offsets_path, and
every field of DetectorConfig (same names), e.g. confirm_scans:=3.

    python3 object_detector_node.py --ros-args -p mission_path:=/workspace/maps/paper_test
"""

from __future__ import annotations

import json
import sys
from dataclasses import fields
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry, Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception_lib.geometry import Pose2D, load_mission, yaw_from_quaternion  # noqa: E402
from perception_lib.objects import DetectorConfig, UnexpectedObjectDetector  # noqa: E402
from perception_lib.offsets import load_offsets  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def path_points(msg: PathMsg) -> list | None:
    """(x, y) list from a /job/path message; None when the path is empty (idle)."""
    pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
    return pts if len(pts) >= 2 else None


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class ObjectDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__("unexpected_object_detector")
        mission_path = self.declare_parameter("mission_path", "").value
        offsets_path = self.declare_parameter("cad_offsets_path", "").value
        scan_topic = self.declare_parameter("scan_topic", "/scan").value
        pose_topic = self.declare_parameter("pose_topic", "/odometry/global").value
        path_topic = self.declare_parameter("path_topic", "/job/path").value
        cfg = DetectorConfig()
        for f in fields(DetectorConfig):
            setattr(cfg, f.name, type(getattr(cfg, f.name))(
                self.declare_parameter(f.name, getattr(cfg, f.name)).value))

        mission = None
        if mission_path:
            mission = load_mission(mission_path)
            self.get_logger().info(f"map from {mission_path}: {len(mission.map_segments)} edges")
        else:
            self.get_logger().warn("no mission_path: every return counts as unexplained")
        off = load_offsets(offsets_path or None)
        self.get_logger().info(f"lidar at ({off.lidar.x}, {off.lidar.y}) m, offsets: {off.source}")
        self.detector = UnexpectedObjectDetector(mission, off.lidar, off.footprint, cfg)

        self.pose: Pose2D | None = None
        self.pose_stamp: float | None = None
        self.turn_rate = 0.0                  # robot yaw rate from the pose's twist (rad/s)
        self.path = None
        self.stop = True                      # until the first scan says otherwise
        self.last_status: dict = {"stop": True, "reason": "starting"}
        self.scan_timeout_s = float(self.declare_parameter("scan_timeout_s", 0.5).value)
        self.last_scan_wall = None            # node clock time of the last scan

        self.pub_objects = self.create_publisher(String, "/objects/unexpected", 10)
        self.pub_stop = self.create_publisher(Bool, "/safety/stop", LATCHED)
        self.pub_status = self.create_publisher(String, "/safety/status", 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, pose_topic, self.on_pose, qos_profile_sensor_data)
        # W3 publishes /job/path latched: subscribe latched to get the current one.
        self.create_subscription(PathMsg, path_topic, self.on_path, LATCHED)
        self.create_timer(0.2, self.heartbeat)
        self.publish_stop(True)

    def on_pose(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        self.pose = Pose2D(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.pose_stamp = stamp_s(msg.header)
        self.turn_rate = float(msg.twist.twist.angular.z)

    def on_path(self, msg: PathMsg) -> None:
        self.path = path_points(msg)

    def on_scan(self, msg: LaserScan) -> None:
        self.last_scan_wall = self.get_clock().now()
        out = self.detector.process_scan(stamp_s(msg.header), msg.ranges, msg.angle_min,
                                         msg.angle_increment, self.pose, self.pose_stamp,
                                         self.path, self.turn_rate)
        self.pub_objects.publish(String(data=json.dumps(out.objects)))
        self.last_status = {"stop": out.stop, "reason": out.reason, "stamp": stamp_s(msg.header),
                            "objects": len(out.objects), **out.status}
        self.pub_status.publish(String(data=json.dumps(self.last_status)))
        if out.stop != self.stop:
            self.get_logger().warn(f"safety stop {'ON' if out.stop else 'off'}: {out.reason}")
            self.publish_stop(out.stop)

    def publish_stop(self, value: bool) -> None:
        self.stop = value
        self.pub_stop.publish(Bool(data=value))

    def heartbeat(self) -> None:
        # No scans = blind: request a stop until they come back.
        now = self.get_clock().now()
        if self.last_scan_wall is None or                 (now - self.last_scan_wall).nanoseconds * 1e-9 > self.scan_timeout_s:
            if not self.stop:
                self.get_logger().warn("safety stop ON: no lidar scans")
            self.stop = True
            self.pub_status.publish(String(data=json.dumps({"stop": True, "reason": "no lidar scans"})))
        # Regular republish, so a consumer can treat silence (> 1 s) as "stop".
        self.pub_stop.publish(Bool(data=self.stop))


def main() -> None:
    rclpy.init()
    node = ObjectDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
