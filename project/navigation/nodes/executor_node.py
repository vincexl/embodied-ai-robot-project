#!/usr/bin/env python3
"""Executor node: runs one line on request, as a ROS node (NV-1..NV-5).

Claude-written (2026-11-20). For callers that do not import navigation.api. The
agent normally calls Navigator.execute_line in its own process; do not use both
at once, because only one of them may command /pico/cmd_vel.

Subscribes  /nav/execute_line   std_msgs/String   a line id ("L1"), or JSON {"line_id": "L1"}
            /nav/stop           std_msgs/String   any text = stop now (pen up, wheels stopped);
                                                  latched until /nav/clear_stop
            /nav/clear_stop     std_msgs/String
            /job/plan_request   std_msgs/String   JSON {"extra_obstacles": [...]} adds obstacles
            (+ everything ros_io.RosRobotIO subscribes)
Publishes   /nav/result         std_msgs/String   JSON result of each line (format in README)
            (+ /pico/cmd_vel, /pico/pen/cmd, /job/path, /job/plan, /job/plan_json)
"""
from __future__ import annotations

import json
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # project/

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from navigation.api import Navigator, active_mission_path  # noqa: E402


class ExecutorNode(Node):
    def __init__(self) -> None:
        super().__init__("line_executor")
        self.declare_parameter("mission", str(active_mission_path()))
        self.declare_parameter("require_safety", True)
        self.nav = Navigator(self.get_parameter("mission").value, node=self,
                             require_safety=bool(self.get_parameter("require_safety").value))
        self.result_pub = self.create_publisher(String, "/nav/result", 10)
        self.create_subscription(String, "/nav/execute_line", self.on_execute, 10)
        self.create_subscription(String, "/nav/stop", lambda m: self.nav.stop(m.data or "/nav/stop"), 10)
        self.create_subscription(String, "/nav/clear_stop", lambda _m: self.nav.clear_stop(), 10)
        self.create_subscription(String, "/job/plan_request", self.on_plan_request, 10)

    def on_execute(self, m: String) -> None:
        text = m.data.strip()
        try:
            line_id = json.loads(text)["line_id"] if text.startswith("{") else text
        except (ValueError, KeyError):
            self.result_pub.publish(String(data=json.dumps({"status": "refused", "reason": "bad request"})))
            return

        def run() -> None:
            res = self.nav.execute_line(line_id)
            self.result_pub.publish(String(data=json.dumps(res)))
            self.get_logger().info(f"{line_id}: {res['status']} {res.get('reason', '')}")
        threading.Thread(target=run, daemon=True).start()

    def on_plan_request(self, m: String) -> None:
        try:
            req = json.loads(m.data or "{}")
        except ValueError:
            return
        if req.get("extra_obstacles"):
            self.nav.add_obstacles(req["extra_obstacles"])


def main() -> None:
    rclpy.init()
    node = ExecutorNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.nav.executor.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
