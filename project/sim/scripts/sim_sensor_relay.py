#!/usr/bin/env python3
"""Simulated lidar and downward camera, published like the real drivers (SM-3, SM-6).

Claude-written, 2026-11-20.

  /sim/scan_raw  (Gazebo gpu_lidar)  ->  /scan                  LaserScan, frame laser,
                                        720 bins from -pi, returns under 0.12 m and
                                        no-returns set to +inf, as my_rplidar's lidar_node does
  /sim/camera_down_raw (Gazebo)      ->  /camera/down/image      Image, frame camera_down
                                        /camera/down/camera_info

Stamps are replaced with the node clock's now() (sim time under use_sim_time). QoS: sensor
data (best effort), like the real lidar node.

Lidar dropout for scenario S5 (sim only): no /scan for a while, started by either
  service /sim/lidar_dropout  sim_interfaces/srv/LidarDropout  {duration_s} -> {success, message}
  topic   /sim/lidar_fault    std_msgs/Float32  data = seconds       (W6's adapter uses this)
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from sim_interfaces.srv import LidarDropout
from std_msgs.msg import Float32

from sim_pico_logic import LIDAR_RANGE_MAX, LIDAR_RANGE_MIN, filter_ranges


class SensorRelay(Node):
    def __init__(self) -> None:
        super().__init__("sim_sensor_relay")
        self.declare_parameter("range_min", LIDAR_RANGE_MIN)
        self.declare_parameter("hfov", 1.05)
        self.range_min = float(self.get_parameter("range_min").value)
        self.hfov = float(self.get_parameter("hfov").value)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.image_pub = self.create_publisher(Image, "/camera/down/image", qos_profile_sensor_data)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/down/camera_info", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/sim/scan_raw", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, "/sim/camera_down_raw", self.on_image, qos_profile_sensor_data)
        self.dropout_until = 0.0
        self.dropped = 0
        self.create_service(LidarDropout, "/sim/lidar_dropout", self.on_dropout_srv)
        self.create_subscription(Float32, "/sim/lidar_fault", lambda m: self.start_dropout(m.data), 10)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def start_dropout(self, seconds: float) -> str:
        self.dropout_until = self.now() + max(0.0, float(seconds))
        self.dropped = 0
        text = f"lidar dropout: no /scan for {max(0.0, float(seconds)):.1f} s (sim time)"
        self.get_logger().warn(text)
        return text

    def on_dropout_srv(self, req, res):
        if not math.isfinite(req.duration_s):
            res.success, res.message = False, "duration_s must be a number"
            return res
        res.success, res.message = True, self.start_dropout(req.duration_s)
        return res

    def on_scan(self, msg: LaserScan) -> None:
        if self.now() < self.dropout_until:
            self.dropped += 1
            return
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "laser"
        msg.ranges = filter_ranges(list(msg.ranges), self.range_min, LIDAR_RANGE_MAX)
        msg.range_min = self.range_min
        msg.range_max = LIDAR_RANGE_MAX
        msg.scan_time = 0.1
        msg.time_increment = msg.scan_time / max(len(msg.ranges), 1)
        if not msg.intensities:
            msg.intensities = [0.0] * len(msg.ranges)
        self.scan_pub.publish(msg)

    def on_image(self, msg: Image) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_down"
        self.image_pub.publish(msg)
        self.info_pub.publish(self.camera_info(msg))

    def camera_info(self, img: Image) -> CameraInfo:
        """Ideal pinhole model of the simulated camera (no distortion)."""
        info = CameraInfo()
        info.header = img.header
        info.width, info.height = img.width, img.height
        f = img.width / 2.0 / math.tan(self.hfov / 2.0)
        cx, cy = img.width / 2.0, img.height / 2.0
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info


def main() -> None:
    rclpy.init()
    node = SensorRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
