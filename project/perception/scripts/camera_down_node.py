#!/usr/bin/env python3
"""ROS 2 node: the downward ESP32-CAM -> /camera/down/image (VS-1, real mode).

Claude-written (2026-11-20). In simulation W2's Gazebo camera publishes the
same topic and this node is not started.

Reads either the MJPEG stream of project/firmware/esp32cam_down (preferred,
http://CAMERA_IP:81/stream) or polls single photos (http://CAMERA_IP/capture,
the Module 8 firmware). Each frame is decoded with Pillow (no cv_bridge: it is
built against numpy 1 and the container has numpy 2) and published as
sensor_msgs/Image, mono8 by default.

Timestamp: the time the JPEG finished arriving minus `latency_s` (the
estimated exposure + encode + Wi-Fi delay). The ESP32 clock is not synced to
ROS, so this is an estimate; measure it with the procedure in ../README.md.

Parameters:
    url            camera URL (required): .../stream or .../capture
    mode           auto | stream | capture (auto: from the URL)
    gray           true = mono8, false = rgb8
    frame_id       camera_down
    latency_s      0.06
    capture_hz     10 (capture mode: highest poll rate)
    timeout_s      3.0
    led_duty       -1 (leave the LED alone) or 0..255: set at start and after every
                   reconnect, since the camera forgets it when it restarts (2026-11-30)

    python3 camera_down_node.py --ros-args -p url:=http://192.168.1.50:81/stream
"""

from __future__ import annotations

import sys
import threading
import time
import urllib.parse
import urllib.request
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception_lib.mjpeg import MjpegSplitter, decode_jpeg  # noqa: E402


def to_image_msg(arr: np.ndarray, stamp: Time, frame_id: str) -> Image:
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = int(arr.shape[0]), int(arr.shape[1])
    channels = 1 if arr.ndim == 2 else arr.shape[2]
    msg.encoding = "mono8" if channels == 1 else "rgb8"
    msg.is_bigendian = 0
    msg.step = msg.width * channels
    msg.data = np.ascontiguousarray(arr, dtype=np.uint8).tobytes()
    return msg


class CameraDownNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_down")
        self.url = self.declare_parameter("url", "").value
        mode = self.declare_parameter("mode", "auto").value
        self.gray = bool(self.declare_parameter("gray", True).value)
        self.frame_id = self.declare_parameter("frame_id", "camera_down").value
        self.latency_s = float(self.declare_parameter("latency_s", 0.06).value)
        self.capture_hz = float(self.declare_parameter("capture_hz", 10.0).value)
        self.timeout_s = float(self.declare_parameter("timeout_s", 3.0).value)
        self.led_duty = int(self.declare_parameter("led_duty", -1).value)
        if not self.url:
            raise SystemExit("set the camera URL: -p url:=http://CAMERA_IP:81/stream")
        self.mode = mode if mode != "auto" else ("stream" if "stream" in self.url else "capture")
        self.pub = self.create_publisher(Image, "/camera/down/image", qos_profile_sensor_data)
        self.frames = 0
        self.total_frames = 0
        self.running = True
        self.create_timer(10.0, self.report)
        self._t0 = time.monotonic()
        threading.Thread(target=self.run, daemon=True).start()
        self.get_logger().info(f"camera {self.url} ({self.mode} mode)")

    def stamp(self) -> Time:
        now = self.get_clock().now().nanoseconds - int(self.latency_s * 1e9)
        return Time(sec=now // 1_000_000_000, nanosec=now % 1_000_000_000)

    def publish_jpeg(self, data: bytes) -> None:
        stamp = self.stamp()                  # taken before decoding: decode time is ours
        try:
            arr = decode_jpeg(data, gray=self.gray)
        except Exception as exc:              # a torn frame: skip it
            self.get_logger().warn(f"bad JPEG ({len(data)} bytes): {exc}")
            return
        self.pub.publish(to_image_msg(arr, stamp, self.frame_id))
        self.frames += 1
        self.total_frames += 1

    def set_led(self) -> None:
        """The firmware's /led?duty=N on port 80 of the camera, whatever port the frames use."""
        if self.led_duty < 0:
            return
        parts = urllib.parse.urlsplit(self.url)
        url = f"{parts.scheme}://{parts.hostname}/led?duty={self.led_duty}"
        with urllib.request.urlopen(url, timeout=self.timeout_s) as r:
            r.read()
        self.get_logger().info(f"camera LED set to {self.led_duty}")

    def run(self) -> None:
        backoff = 0.5
        while self.running and rclpy.ok():
            before = self.total_frames
            try:
                self.set_led()
                if self.mode == "stream":
                    self.read_stream()
                else:
                    self.poll_capture()
            except Exception as exc:          # Wi-Fi drop, camera reboot: retry
                if self.total_frames > before:
                    backoff = 0.5             # it was working: retry quickly
                self.get_logger().warn(f"camera error: {exc}; retry in {backoff:.1f} s")
                time.sleep(backoff)
                backoff = min(backoff * 2, 5.0)

    def read_stream(self) -> None:
        splitter = MjpegSplitter()
        with urllib.request.urlopen(self.url, timeout=self.timeout_s) as r:
            while self.running:
                chunk = r.read1(4096) if hasattr(r, "read1") else r.read(4096)
                if not chunk:
                    raise ConnectionError("stream ended")
                for frame in splitter.feed(chunk):
                    self.publish_jpeg(frame)

    def poll_capture(self) -> None:
        period = 1.0 / max(self.capture_hz, 0.1)
        while self.running:
            t = time.monotonic()
            with urllib.request.urlopen(self.url, timeout=self.timeout_s) as r:
                self.publish_jpeg(r.read())
            time.sleep(max(0.0, period - (time.monotonic() - t)))

    def report(self) -> None:
        dt = time.monotonic() - self._t0
        self.get_logger().info(f"{self.frames / dt:.1f} frames/s over the last {dt:.0f} s")
        self.frames, self._t0 = 0, time.monotonic()


def main() -> None:
    rclpy.init()
    node = CameraDownNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
