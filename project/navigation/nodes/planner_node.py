#!/usr/bin/env python3
"""Planner node: publishes the job plan for RViz and for other nodes (PL-1, PL-6).

Claude-written (2026-11-20). The agent normally plans through navigation.api
(Navigator.plan_job), which publishes the same topics; this node is for running
the planner without the agent (RViz checks, scenario scripts).

Subscribes  /odometry/global     the plan starts from the current pose (else the dock)
            /job/plan_request    std_msgs/String JSON {"done": [...], "partial": {id: [[a, b]]},
                                 "extra_obstacles": [{"id", "x", "y", "size_m"} | {"id", "polygon"}]}
Publishes   /job/plan            visualization_msgs/MarkerArray (latched)
            /job/plan_json       std_msgs/String, the plan JSON (latched; format in README)
            /job/plan_text       std_msgs/String, the terminal summary (latched)
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # project/

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from visualization_msgs.msg import MarkerArray  # noqa: E402

from navigation.api import active_mission_path  # noqa: E402
from navigation.mission import load_mission  # noqa: E402
from navigation.planner import Planner, plan_summary_text  # noqa: E402
from navigation.robot import load_geometry  # noqa: E402
from navigation.ros_io import LATCHED, plan_markers, yaw_of  # noqa: E402


class PlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("job_planner")
        self.declare_parameter("mission", str(active_mission_path()))
        self.mission = load_mission(self.get_parameter("mission").value)
        self.robot = load_geometry()
        self.pose = None
        self.marker_pub = self.create_publisher(MarkerArray, "/job/plan", LATCHED)
        self.json_pub = self.create_publisher(String, "/job/plan_json", LATCHED)
        self.text_pub = self.create_publisher(String, "/job/plan_text", LATCHED)
        self.create_subscription(Odometry, "/odometry/global", self.on_pose, 10)
        self.create_subscription(String, "/job/plan_request", self.on_request, 10)
        self.replan({})

    def on_pose(self, m: Odometry) -> None:
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_request(self, m: String) -> None:
        try:
            req = json.loads(m.data or "{}")
        except ValueError as exc:
            self.get_logger().error(f"bad /job/plan_request: {exc}")
            return
        self.replan(req)

    def replan(self, req: dict) -> None:
        planner = Planner(self.mission, self.robot, extra=req.get("extra_obstacles"))
        plan = planner.plan(start=self.pose or self.mission.dock, done=req.get("done"),
                            partial=req.get("partial"))
        text = plan_summary_text(plan)
        self.marker_pub.publish(plan_markers(plan, self.mission, self.get_clock().now().to_msg()))
        self.json_pub.publish(String(data=json.dumps(plan)))
        self.text_pub.publish(String(data=text))
        self.get_logger().info("\n" + text)


def main() -> None:
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
