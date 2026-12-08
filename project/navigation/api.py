"""Python API for the agent's tools (W5): plan the job, run one line, stop.

Claude-written (2026-11-20). Runs the executor in the caller's process on its own
rclpy node (like project/agent/car_tools.py does), so a tool call blocks until
the line is done or aborted and returns a result dict.

    from navigation.api import Navigator
    nav = Navigator()                      # mission: maps/active_plan.json -> maps/paper_test
    plan = nav.plan_job()                  # dict; plan["text"] is the terminal summary
    result = nav.execute_line("L1")        # blocks; result["status"]: done / aborted / refused
    nav.stop("operator")                   # from any thread: pen up, wheels stopped, latched
    nav.clear_stop()                       # needed before the next execute_line after stop()
    nav.add_obstacles([{"id": "X1", "x": 1.0, "y": 0.6, "size_m": 0.2}])  # then plan_job() again
    nav.status()                           # pose, localization health, safety state

Done lines and drawn intervals of aborted lines are kept in the Navigator
(nav.executor.done, nav.executor.partial); restore them after a restart with
nav.restore(done=[...], partial={...}) from the job log (AG-5).
"""
from __future__ import annotations

import json
import math
import os
import threading
from pathlib import Path

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from .executor import ExecParams, MotionExecutor
from .mission import REPO_DIR, Mission, default_mission_path, load_mission
from .planner import Planner, plan_summary_text
from .robot import load_geometry
from .ros_io import LATCHED, RosRobotIO, plan_markers


def active_mission_path() -> Path:
    """maps/active_plan.json (W1) names the active plan; else maps/paper_test; else the fixture."""
    env = os.environ.get("NAV_MISSION")
    if env:
        return Path(env)
    active = REPO_DIR / "maps" / "active_plan.json"
    if active.exists():
        try:
            d = json.loads(active.read_text())
            for key in ("mission", "mission_json", "path"):  # W1 writes {"name": ...}
                if key in d:
                    p = Path(d[key])
                    return p if p.is_absolute() else REPO_DIR / p
            name = d.get("name") or d.get("plan")
            if name:
                return REPO_DIR / "maps" / str(name) / "mission.json"
        except ValueError:
            pass
    return default_mission_path()


class Navigator:
    def __init__(self, mission_path: str | Path | None = None, node: Node | None = None,
                 params: ExecParams | None = None, require_safety: bool = True) -> None:
        self.mission_path = Path(mission_path) if mission_path else active_mission_path()
        self.mission: Mission = load_mission(self.mission_path)
        self.robot = load_geometry()
        self.extra: list[dict] = []
        self._own_executor = None
        if node is None:
            if not rclpy.ok():
                rclpy.init()
            node = Node("navigation_api")
            self._own_executor = SingleThreadedExecutor()
            self._own_executor.add_node(node)
            threading.Thread(target=self._own_executor.spin, daemon=True).start()
        self.node = node
        self.io = RosRobotIO(node, require_safety=require_safety)
        self.executor = MotionExecutor(self.io, Planner(self.mission, self.robot), params)
        self.plan_pub = node.create_publisher(MarkerArray, "/job/plan", LATCHED)
        self.plan_json_pub = node.create_publisher(String, "/job/plan_json", LATCHED)
        self.busy = threading.Lock()
        self.last_plan: dict | None = None

    # ----- planning ------------------------------------------------------------
    def plan_job(self, extra_obstacles: list[dict] | None = None) -> dict:
        """Plan every line that is not done, from the current pose (or the dock)."""
        if extra_obstacles is not None:
            self.add_obstacles(extra_obstacles)
        pose = self.io.pose() or self.mission.dock
        plan = self.executor.planner.plan(start=pose, done=sorted(self.executor.done),
                                          partial=self.executor.partial)
        plan["text"] = plan_summary_text(plan)
        self.last_plan = plan
        self.plan_pub.publish(plan_markers(plan, self.mission, self.node.get_clock().now().to_msg()))
        self.plan_json_pub.publish(String(data=json.dumps(plan)))
        return plan

    def add_obstacles(self, items: list[dict]) -> None:
        """Objects the operator confirmed (PL-6): the planner avoids them from now on."""
        known = {o.get("id") for o in self.extra}
        self.extra += [it for it in items if it.get("id") not in known]
        self.executor.planner = Planner(self.mission, self.robot, extra=self.extra)

    def preview(self, line_id: str | None = None, goal: tuple | None = None) -> str | None:
        """Have the detector check the route to a line or a point. No motion."""
        if not self.busy.acquire(blocking=False):
            return None
        try:
            return (self.executor.preview_line(line_id) if line_id is not None
                    else self.executor.preview_goal((float(goal[0]), float(goal[1]))))
        finally:
            self.busy.release()

    def restore(self, done: list[str] | None = None, partial: dict | None = None) -> None:
        self.executor.done = set(done or [])
        self.executor.partial = dict(partial or {})

    # ----- motion -----------------------------------------------------------------
    def set_draw_settings(self, **settings) -> dict:
        """Drawing speed, steering look-ahead and pen depth for the lines that follow
        (executor.set_draw_settings). Not while a line is running."""
        if not self.busy.acquire(blocking=False):
            raise RuntimeError("a line is running: settings are changed between lines")
        try:
            return self.executor.set_draw_settings(**settings)
        finally:
            self.busy.release()

    def execute_line(self, line_id: str) -> dict:
        if not self.busy.acquire(blocking=False):
            return {"line_id": line_id, "status": "refused", "reason": "another line is running"}
        result: dict = {}
        try:
            result = self.executor.execute_line(line_id)
            return result
        finally:
            self._idle(result)
            self.busy.release()

    def _idle(self, result: dict) -> None:
        """Erase the path only after a finished move. After a stop it stays, so the detector
        goes on judging the route, not whatever the car happens to point at."""
        if result.get("status") == "done":
            self.io.publish_path([])

    def go_to(self, x: float, y: float) -> dict:
        """Pen-up move to (x, y). A goal within 2 cm of the dock also ends on the dock
        heading, so the next job starts as from the dock (Claude, 2026-11-26)."""
        if not self.busy.acquire(blocking=False):
            return {"status": "refused", "reason": "a line is running"}
        result: dict = {}
        try:
            d = self.mission.dock
            heading = d[2] if math.hypot(x - d[0], y - d[1]) <= 0.02 else None
            result = self.executor.go_to((float(x), float(y)), heading)
            return result
        finally:
            self._idle(result)
            self.busy.release()

    def stop(self, reason: str = "agent") -> dict:
        self.io.agent_stop = f"stop requested by {reason}"
        self.executor.stop()
        return {"stopped": True, "pose": self.status()["pose"]}

    def clear_stop(self) -> None:
        self.io.agent_stop = None

    def status(self) -> dict:
        p = self.io.pose()
        return {"pose": None if p is None else {"x": round(p[0], 4), "y": round(p[1], 4),
                                                "heading_deg": round(math.degrees(p[2]), 2)},
                "localization": self.io.health(), "stop": self.io.stop_requested(),
                "busy": self.busy.locked(), "done": sorted(self.executor.done),
                "partial": self.executor.partial, "mission": str(self.mission_path)}
