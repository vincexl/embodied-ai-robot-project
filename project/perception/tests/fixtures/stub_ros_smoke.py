#!/usr/bin/env python3
"""ROS smoke test stub for the W4 nodes (no robot, no Gazebo).

Claude-written (2026-11-20). Serves a fake ESP32-CAM MJPEG stream on
127.0.0.1:8090/stream (rendered frames of an ink line 3 mm left of the pen),
publishes /scan (the fixture boxes + a 5 cm object 0.4 m ahead),
/odometry/global (robot on L1 driving +x at 0.05 m/s) and /pico/drive/status
(pen down), and counts what the W4 nodes publish. Prints one JSON line and
exits after `--seconds`.

    python3 stub_ros_smoke.py --seconds 8     # with perception.launch.py mode:=real running
"""

import argparse
import io
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Int32MultiArray, String

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE))
from perception_lib.geometry import Pose2D  # noqa: E402
from perception_lib.homography import load_config  # noqa: E402
from synthetic import ANGLE_INC, ANGLE_MIN, N_BINS, line_darkness, render_floor, scan  # noqa: E402

BOXES = [o["polygon"] for o in json.loads((HERE / "mission_paper.json").read_text())["obstacles"]]


def make_jpeg() -> bytes:
    cal = load_config()
    img = render_floor(cal["H"], cal["image_width"], cal["image_height"],
                       line_darkness((-40.0, 3.0), 0.0, 1.2), noise=6.0)
    buf = io.BytesIO()
    PILImage.fromarray(img).save(buf, "JPEG", quality=80)
    return buf.getvalue()


JPEG = make_jpeg()


class Stream(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace;boundary=frame")
        self.end_headers()
        try:
            while True:
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(JPEG)).encode() + b"\r\n\r\n" + JPEG + b"\r\n")
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *a):
        pass


class Stub(Node):
    def __init__(self):
        super().__init__("w4_smoke_stub")
        self.t0 = time.monotonic()
        self.pub_scan = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, "/odometry/global", 10)
        self.pub_status = self.create_publisher(Int32MultiArray, "/pico/drive/status", 10)
        self.counts = {"objects_msgs": 0, "objects_nonempty": 0, "image": 0, "line_check": 0,
                       "line_present": 0}
        self.stop_values, self.last = [], {}
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/objects/unexpected", self.on_objects, 10)
        self.create_subscription(Bool, "/safety/stop", lambda m: self.stop_values.append(m.data),
                                 latched)
        self.create_subscription(Image, "/camera/down/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, "/line_check", self.on_check, 10)
        self.create_timer(0.1, self.tick)

    def pose(self) -> Pose2D:
        return Pose2D(0.6 + 0.05 * (time.monotonic() - self.t0), 0.75, 0.0)

    def tick(self):
        now = self.get_clock().now().to_msg()
        p = self.pose()
        o = Odometry()
        o.header.stamp, o.header.frame_id = now, "map"
        o.pose.pose.position.x, o.pose.pose.position.y = p.x, p.y
        o.pose.pose.orientation.w = 1.0
        self.pub_odom.publish(o)
        s = LaserScan()
        s.header.stamp, s.header.frame_id = now, "laser"
        s.angle_min, s.angle_increment = ANGLE_MIN, ANGLE_INC
        s.angle_max = ANGLE_MIN + (N_BINS - 1) * ANGLE_INC
        s.range_min, s.range_max = 0.12, 12.0
        s.ranges = [float(r) for r in scan(p, BOXES, [(p.x + 0.55, 0.75, 0.05)])]
        self.pub_scan.publish(s)
        self.pub_status.publish(Int32MultiArray(data=[1, 12000, 1, 100]))

    def on_objects(self, m):
        self.counts["objects_msgs"] += 1
        objs = json.loads(m.data)
        if objs:
            self.counts["objects_nonempty"] += 1
            self.last["object"] = objs[0]

    def on_image(self, m):
        self.counts["image"] += 1
        self.last["image"] = f"{m.width}x{m.height} {m.encoding}"

    def on_check(self, m):
        self.counts["line_check"] += 1
        d = json.loads(m.data)
        self.counts["line_present"] += int(d["present"])
        self.last["line_check"] = d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=8.0)
    a = ap.parse_args()
    server = ThreadingHTTPServer(("127.0.0.1", 8090), Stream)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init()
    node = Stub()
    end = time.monotonic() + a.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    print("SMOKE " + json.dumps({"counts": node.counts, "stop_values_seen": sorted(set(node.stop_values)),
                                 "last": node.last}))
    node.destroy_node()
    rclpy.try_shutdown()
    server.shutdown()


if __name__ == "__main__":
    main()
