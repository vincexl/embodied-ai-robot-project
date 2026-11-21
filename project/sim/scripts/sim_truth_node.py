#!/usr/bin/env python3
"""Ground truth logger and pen trace (SM-5, SM-8).

Claude-written, 2026-11-20.

Subscribes  /sim/ground_truth     nav_msgs/Odometry   Gazebo's true base_link pose in the
                                                      world (= map = drawing frame), 50 Hz
            /pico/drive/status    std_msgs/Int32MultiArray   pen_state (1 = down)
Publishes   /sim/pen_trace        visualization_msgs/MarkerArray   ink polylines for RViz, 2 Hz
Writes, in <run_dir>:
            ground_truth.csv      t_wall, t_sim, x, y, yaw, pen_x, pen_y, pen_state   (50 Hz)
            pen_trace.csv         stroke, t_wall, x, y, t_sim   (pen tip while down, every >= 1 mm)
Draws ink in Gazebo: thin dark boxes, no collision, batched into one model per second.
"""

from __future__ import annotations

import csv
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray
from visualization_msgs.msg import Marker, MarkerArray

from gz_util import ink_model_sdf, ink_segment_visual, load_offsets, spawn_sdf, spawn_with_retry
from pen_trace_logic import PenTracer, pen_tip_world, yaw_from_quaternion

PEN_STATE_DOWN = 1


class TruthNode(Node):
    def __init__(self) -> None:
        super().__init__("sim_truth")
        self.declare_parameter("run_dir", "/tmp/sim_run")
        self.declare_parameter("world", "default")
        self.declare_parameter("offsets", "")
        self.declare_parameter("ink_width", 0.002)          # m; a fine Sharpie line
        self.declare_parameter("draw_ink", True)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.world = str(p("world"))
        self.ink_width = float(p("ink_width"))
        self.draw_ink = bool(p("draw_ink"))
        offsets = load_offsets(p("offsets") or None)
        self.pen_x, self.pen_y = offsets["pen_tip"]["x"], offsets["pen_tip"]["y"]
        run_dir = str(p("run_dir"))
        os.makedirs(run_dir, exist_ok=True)

        self.gt_file = open(os.path.join(run_dir, "ground_truth.csv"), "w", newline="")
        self.gt = csv.writer(self.gt_file)
        self.gt.writerow(["t_wall", "t_sim", "x", "y", "yaw", "pen_x", "pen_y", "pen_state"])
        self.trace_file = open(os.path.join(run_dir, "pen_trace.csv"), "w", newline="")
        self.trace = csv.writer(self.trace_file)
        self.trace.writerow(["stroke", "t_wall", "x", "y", "t_sim"])
        self.rows = 0

        self.pen_state = 4                   # not homed until the sim Pico says otherwise
        self.tracer = PenTracer()
        self.pending: list[str] = []         # ink visuals not yet in Gazebo
        self.batch = 0
        self.lock = threading.Lock()
        self.spawning = False

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self.on_status, reliable)
        self.create_subscription(Odometry, "/sim/ground_truth", self.on_truth, qos_profile_sensor_data)
        self.marker_pub = self.create_publisher(MarkerArray, "/sim/pen_trace", 1)
        self.create_timer(0.5, self.publish_markers)
        self.create_timer(1.0, self.flush_ink)
        self.get_logger().info(f"Logging ground truth and pen trace to {run_dir}")

    def on_status(self, msg: Int32MultiArray) -> None:
        if len(msg.data) >= 3:
            self.pen_state = int(msg.data[2])

    def on_truth(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        x, y = pose.position.x, pose.position.y
        q = pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        tip = pen_tip_world(x, y, yaw, self.pen_x, self.pen_y)
        t_wall = time.time()
        t_sim = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.gt.writerow([f"{t_wall:.3f}", f"{t_sim:.3f}", f"{x:.5f}", f"{y:.5f}", f"{yaw:.5f}",
                          f"{tip[0]:.5f}", f"{tip[1]:.5f}", self.pen_state])
        new_points, segments = self.tracer.update(tip, self.pen_state == PEN_STATE_DOWN)
        for stroke, px, py in new_points:
            self.trace.writerow([stroke, f"{t_wall:.3f}", f"{px:.5f}", f"{py:.5f}", f"{t_sim:.3f}"])
        if segments and self.draw_ink:
            with self.lock:
                for a, b in segments:
                    self.pending.append(ink_segment_visual(len(self.pending), a[0], a[1], b[0], b[1],
                                                           self.ink_width))
        self.rows += 1
        if self.rows % 50 == 0:
            self.gt_file.flush()
            self.trace_file.flush()

    def flush_ink(self) -> None:
        """Spawn the pending ink as one model, in a thread: `ign service` blocks ~0.2 s."""
        with self.lock:
            if self.spawning or not self.pending:
                return
            visuals, self.pending = self.pending, []
            self.spawning = True
            self.batch += 1
            name = f"ink_{self.batch}"
        threading.Thread(target=self._spawn, args=(name, visuals), daemon=True).start()

    def _spawn(self, name: str, visuals: list[str]) -> None:
        sdf = ink_model_sdf(name, visuals)
        # 2 s per try: the camera passes over new ink ~2.5 s after the pen draws it, so a
        # lost request must be re-sent quickly to keep the line check's view honest.
        ok, text, calls = spawn_with_retry(lambda: spawn_sdf(self.world, [sdf], timeout_ms=2000))
        if not ok:
            self.get_logger().warn(f"ink {name} not drawn in Gazebo after {calls} tries: {text[:120]}")
        elif calls > 1:
            self.get_logger().info(f"ink {name} drawn on try {calls}")
        with self.lock:
            self.spawning = False

    def publish_markers(self) -> None:
        markers = MarkerArray()
        for i, stroke in enumerate(self.tracer.all_strokes()):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id = "pen_trace", i
            m.type, m.action = Marker.LINE_STRIP, Marker.ADD
            m.scale.x = max(self.ink_width, 0.003)
            m.color.r = m.color.g = m.color.b = 0.05
            m.color.a = 1.0
            m.pose.orientation.w = 1.0
            m.points = [Point(x=px, y=py, z=0.001) for px, py in stroke]
            if len(m.points) == 1:
                m.points.append(m.points[0])
            markers.markers.append(m)
        if markers.markers:
            self.marker_pub.publish(markers)

    def close(self) -> None:
        self.gt_file.close()
        self.trace_file.close()


def main() -> None:
    rclpy.init()
    node = TruthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
