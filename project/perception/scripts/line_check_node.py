#!/usr/bin/env python3
"""ROS 2 node: downward-camera line check (VS-3), missing-line monitor (VS-4),
per-line camera summary (VS-5).

Claude-written (2026-11-20). Wraps perception_lib.line_detect and line_monitor.

Subscribes:
    /camera/down/image  sensor_msgs/Image (mono8, rgb8, bgr8, rgba8)
    /odometry/global    nav_msgs/Odometry (map frame): picks the planned line,
                        puts ink points on the map, measures travel
    /pico/drive/status  std_msgs/Int32MultiArray [drive, battery_mV, pen_state, pen_position]
Publishes:
    /line_check          std_msgs/String  {"present", "offset_mm", "angle_deg", "stamp"}
                         (section 6.1; offset_mm and angle_deg are null when
                         present is false)
    /line_check/detail   std_msgs/String  the same plus line_id, ink_xy, reason, ...
    /line_check/missing  std_msgs/Bool    VS-4 alarm, latched; true = line missing for
                         more than 5 cm with the pen down: stop and ask the operator
    /line_check/summary  std_msgs/String  VS-5 summary, one per pen-down stretch
                         (also appended to summary_log if set)

Parameters: calibration_path (default config/camera_down.yaml), mission_path,
cad_offsets_path, missing_limit_m (0.05), max_rate_hz (15), summary_log ('').
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Int32MultiArray, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception_lib.geometry import Pose2D, load_mission, yaw_from_quaternion  # noqa: E402
from perception_lib.homography import load_config  # noqa: E402
from perception_lib.line_detect import LineDetectConfig, detect_line  # noqa: E402
from perception_lib.line_monitor import (LineMonitor, pen_mm_to_map,  # noqa: E402
                                         planned_in_pen_frame, select_planned_line)
from perception_lib.offsets import load_offsets  # noqa: E402

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def image_to_array(msg: Image) -> np.ndarray:
    channels = {"mono8": 1, "8UC1": 1, "rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}
    ch = channels.get(msg.encoding)
    if ch is None:
        raise ValueError(f"unsupported encoding {msg.encoding}")
    a = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    a = a.reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if msg.encoding.startswith("bgr"):
        a = a[..., [2, 1, 0]]
    return a[..., 0] if ch == 1 else a[..., :3]


def clean(v: float):
    return None if v is None or not math.isfinite(v) else round(float(v), 3)


class LineCheckNode(Node):
    def __init__(self) -> None:
        super().__init__("line_check")
        calib = self.declare_parameter("calibration_path", "").value
        mission_path = self.declare_parameter("mission_path", "").value
        offsets_path = self.declare_parameter("cad_offsets_path", "").value
        limit = float(self.declare_parameter("missing_limit_m", 0.05).value)
        self.min_period = 1.0 / float(self.declare_parameter("max_rate_hz", 15.0).value)
        self.summary_log = self.declare_parameter("summary_log", "").value

        self.cal = load_config(calib or None)
        if not self.cal.get("calibrated"):
            self.get_logger().warn("camera_down.yaml is the uncalibrated placeholder: "
                                   "offsets are only as good as the CAD guess (run VS-2)")
        off = load_offsets(offsets_path or None)
        self.pen_xy = (off.pen_tip.x, off.pen_tip.y)
        self.mission = load_mission(mission_path) if mission_path else None
        cam_from_pen_m = np.asarray(self.cal["camera_center_from_pen_mm"]) / 1000.0
        grace = abs(float(cam_from_pen_m[0])) + 0.01
        self.monitor = LineMonitor(missing_limit_m=limit, grace_m=grace)
        self.cfg = LineDetectConfig()
        self.pose: Pose2D | None = None
        self.last_frame_t = -1e9
        self.missing = False

        self.pub_check = self.create_publisher(String, "/line_check", 10)
        self.pub_detail = self.create_publisher(String, "/line_check/detail", 10)
        self.pub_missing = self.create_publisher(Bool, "/line_check/missing", LATCHED)
        self.pub_summary = self.create_publisher(String, "/line_check/summary", LATCHED)
        self.create_subscription(Image, "/camera/down/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/global", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self.on_status, 10)
        self.create_timer(0.1, self.publish_missing_if_changed)
        self.pub_missing.publish(Bool(data=False))

    def on_pose(self, msg: Odometry) -> None:
        q, p = msg.pose.pose.orientation, msg.pose.pose.position
        self.pose = Pose2D(p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.monitor.update_odom(p.x, p.y)

    def on_status(self, msg: Int32MultiArray) -> None:
        if len(msg.data) < 3:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        summary = self.monitor.update_pen(int(msg.data[2]), now)
        if summary is not None:
            text = json.dumps(summary)
            self.pub_summary.publish(String(data=text))
            self.get_logger().info(f"line summary: {text}")
            if self.summary_log:
                with open(self.summary_log, "a", encoding="utf-8") as f:
                    f.write(text + "\n")

    def homography_for(self, w: int, h: int) -> np.ndarray:
        """Scale the calibrated H if the stream runs at another resolution."""
        sx = self.cal["image_width"] / w
        sy = self.cal["image_height"] / h
        return self.cal["H"] @ np.diag([sx, sy, 1.0])

    def on_image(self, msg: Image) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp - self.last_frame_t < self.min_period:
            return
        self.last_frame_t = stamp
        img = image_to_array(msg)
        H = self.homography_for(img.shape[1], img.shape[0])
        planned, line_id = None, None
        if self.pose is not None:
            sel = select_planned_line(self.mission, self.pose, self.pen_xy)
            if sel is not None:
                line_id, a, b = sel
                planned = planned_in_pen_frame(self.pose, self.pen_xy, a, b)
        res = detect_line(img, H, self.cfg, planned)
        ink_xy = None
        if res.present and self.pose is not None:
            ink_xy = pen_mm_to_map(self.pose, self.pen_xy, res.point_mm)
        self.monitor.update_check(stamp, res.present, res.offset_mm, res.angle_deg,
                                  ink_xy, line_id)
        check = {"present": res.present, "offset_mm": clean(res.offset_mm),
                 "angle_deg": clean(res.angle_deg), "stamp": round(stamp, 3)}
        self.pub_check.publish(String(data=json.dumps(check)))
        detail = dict(check, line_id=line_id, reason=res.reason, pixels=res.pixels,
                      width_mm=clean(res.width_mm), length_mm=clean(res.length_mm),
                      ink_xy=None if ink_xy is None else [round(float(v), 4) for v in ink_xy],
                      reference="planned line" if planned is not None else "robot x axis",
                      **self.monitor.status())
        self.pub_detail.publish(String(data=json.dumps(detail)))

    def publish_missing_if_changed(self) -> None:
        if self.monitor.alarm != self.missing:
            self.missing = self.monitor.alarm
            self.pub_missing.publish(Bool(data=self.missing))
            if self.missing:
                self.get_logger().warn(f"line missing: {self.monitor.status()}")


def main() -> None:
    rclpy.init()
    node = LineCheckNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
