"""ROS 2 side of the agent: what it reads from the robot and the little it publishes.

Claude-written (2026-11-20). Replaces the Nov 9 Mover/CAR_DOCK code in
car_tools.py: the localizer now publishes /odometry/global in the map frame,
which is the drawing frame (FP-7), so the pose is used as it comes, with no
dock offset (paper gap G6).

Reads (REQUIREMENTS 6.1):
    /odometry/global     nav_msgs/Odometry      pose in the drawing frame, and its covariance
    /pico/drive/status   Int32MultiArray        [drive 0/1/2, battery_mV, pen_state, pen_position]
    /objects/unexpected  std_msgs/String JSON   list of {id, x, y, size_m, moving, distance_m}
    /line_check          std_msgs/String JSON   {present, offset_mm, angle_deg, stamp}
    /line_check/summary  std_msgs/String JSON   W4's per-line summary at pen-up (latched)
    /safety/status       std_msgs/String JSON   W4's {stop, reason, person_clear_in_s, ...}
Publishes:
    /pico/pen/cmd        Int32 (reliable)       0 = pen up, only from stop()
    /pico/cmd_vel        Twist (best effort)    zero velocity, only from stop()
    /job/state           std_msgs/String JSON   job state for W1's web page (AG-7)

The agent never drives with these publishers; driving belongs to the navigation
executor (NV-1). They exist so stop_robot can always stop the wheels and lift the
pen, even if the executor has hung (SF-5).

All "age" values use the time the message arrived here (monotonic clock), so a
sender with a wrong clock cannot make stale data look fresh.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Protocol

PEN_UP, PEN_DOWN, PEN_HOME = 0, 1, 2
PEN_STATES = {0: "up", 1: "down", 2: "moving", 3: "homing", 4: "not homed", 5: "fault"}
DRIVE_STATES = {0: "stopped", 1: "driving", 2: "timeout"}


class RobotIO(Protocol):
    """What the job runner and the tools need from the robot (real or stub)."""

    def pose(self) -> dict | None: ...          # {x, y, heading_deg, std_m, age_s} or None
    def status(self) -> dict | None: ...        # {drive, battery_mv, pen_state, pen_position, age_s}
    def objects(self) -> tuple[list[dict], float | None]: ...   # (latest list, age_s or None)
    def start_line_check(self) -> None: ...
    def stop_line_check(self) -> list[dict]: ...
    def line_summary(self) -> tuple[dict | None, float | None]: ...   # (summary, receive time)
    def safety_status(self) -> tuple[dict | None, float | None]: ...  # (status, age_s)
    def stop_motion(self) -> None: ...          # zero cmd_vel and pen up
    def publish_job_state(self, state: dict) -> None: ...


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosRobotIO:
    """The real implementation: one rclpy node spun in a background thread."""

    def __init__(self, node_name: str = "rosa_line_agent"):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Int32, Int32MultiArray, String

        self._Twist, self._Int32, self._String = Twist, Int32, String
        if not rclpy.ok():
            # No rclpy signal handlers: on Ctrl+C they shut the context down before the stop
            # could be published. interrupts.py owns the signals (2026-11-28).
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(node_name)
        self._lock = threading.Lock()
        self._pose: tuple | None = None          # (x, y, yaw, std, t)
        self._status: tuple | None = None        # (drive, mv, pen_state, pen_pos, t)
        self._pen_up_count: int | None = None    # status[6]; None = this firmware has none
        self._pen_ups: list[int] | None = None   # top-stop errors of the pen-ups of this line
        self._objects: tuple[list, float] | None = None
        self._line_checks: list[dict] | None = None
        self._summary: tuple[dict, float] | None = None
        self._safety: tuple[dict, float] | None = None
        self._rejections: list[dict] = []        # localizer updates its gate rejected (LC-3)

        n = self.node
        n.create_subscription(Odometry, "/odometry/global", self._on_pose, 10)
        n.create_subscription(Int32MultiArray, "/pico/drive/status", self._on_status,
                              qos_profile_sensor_data)   # the Pico sends it best effort
        n.create_subscription(String, "/objects/unexpected", self._on_objects, 10)
        n.create_subscription(String, "/line_check", self._on_line_check, qos_profile_sensor_data)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(String, "/line_check/summary", self._on_summary, latched)
        n.create_subscription(String, "/safety/status", self._on_safety, 10)
        n.create_subscription(String, "/localization/events", self._on_loc_event, 50)
        self._pen_pub = n.create_publisher(Int32, "/pico/pen/cmd", reliable)
        self._vel_pub = n.create_publisher(Twist, "/pico/cmd_vel", qos_profile_sensor_data)
        self._state_pub = n.create_publisher(String, "/job/state", latched)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(n)
        threading.Thread(target=self._executor.spin, daemon=True).start()

    # ── callbacks ───────────────────────────────────────────────────────
    def _on_pose(self, msg) -> None:
        p = msg.pose.pose
        cov = msg.pose.covariance
        std = math.sqrt(max(cov[0], cov[7], 0.0))   # worse of the x and y variances
        with self._lock:
            self._pose = (p.position.x, p.position.y, yaw_from_quaternion(p.orientation),
                          std, time.monotonic())

    def _on_status(self, msg) -> None:
        d = list(msg.data) + [0, 0, 0, 0]
        if len(msg.data) >= 2:
            with self._lock:
                self._status = (int(d[0]), int(d[1]), int(d[2]), int(d[3]), time.monotonic())
                # Firmware from 2026-11-30: [5] = how far the pen stage's count was off at its
                # last pen-up (steps), [6] = number of pen-ups. A new count is one more pen-up.
                if len(msg.data) >= 7:
                    count = int(msg.data[6])
                    if (self._pen_up_count is not None and count != self._pen_up_count
                            and self._pen_ups is not None):
                        self._pen_ups.append(int(msg.data[5]))
                    self._pen_up_count = count

    def _on_objects(self, msg) -> None:
        try:
            objs = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(objs, dict):                  # tolerate {"objects": [...]}
            objs = objs.get("objects", [])
        with self._lock:
            self._objects = (list(objs), time.monotonic())

    def _on_line_check(self, msg) -> None:
        with self._lock:
            if self._line_checks is None:
                return
            try:
                check = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            # The pen state when the frame arrived: only pen-down frames check the line being
            # drawn (camera_summary). Pen-up frames during the transit, the approach and the
            # turn after pen-up saw other ink and read up to 27 mm / 5 deg (W8, 2026-11-21).
            if self._status is not None:
                check["pen_state"] = self._status[2]
            self._line_checks.append(check)

    def _on_summary(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._summary = (data, time.monotonic())

    def _on_safety(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._safety = (data, time.monotonic())

    def _on_loc_event(self, msg) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if data.get("event") == "rejected":
            with self._lock:
                self._rejections = (self._rejections + [data])[-50:]

    def take_rejections(self) -> list[dict]:
        """Localizer updates rejected by its gate since the last call (W7, 2026-11-21)."""
        with self._lock:
            out, self._rejections = self._rejections, []
        return out

    # ── RobotIO ─────────────────────────────────────────────────────────
    def line_summary(self) -> tuple[dict | None, float | None]:
        with self._lock:
            return self._summary if self._summary else (None, None)

    def safety_status(self) -> tuple[dict | None, float | None]:
        with self._lock:
            if self._safety is None:
                return None, None
            data, t = self._safety
        return data, round(time.monotonic() - t, 2)

    def pose(self) -> dict | None:
        with self._lock:
            if self._pose is None:
                return None
            x, y, yaw, std, t = self._pose
        return {"x": round(x, 3), "y": round(y, 3), "heading_deg": round(math.degrees(yaw), 1),
                "std_m": round(std, 4), "age_s": round(time.monotonic() - t, 2)}

    def status(self) -> dict | None:
        with self._lock:
            if self._status is None:
                return None
            drive, mv, pen, pos, t = self._status
        return {"drive": drive, "battery_mv": mv, "pen_state": pen, "pen_position": pos,
                "age_s": round(time.monotonic() - t, 2)}

    def objects(self) -> tuple[list[dict], float | None]:
        with self._lock:
            if self._objects is None:
                return [], None
            objs, t = self._objects
        return objs, round(time.monotonic() - t, 2)

    def line_check_running(self) -> bool:
        """True when a line check node is up: its per-line summary is worth waiting for."""
        return self.node.count_publishers("/line_check/summary") > 0

    def start_line_check(self) -> None:
        with self._lock:
            self._line_checks = []
            self._pen_ups = []

    def pen_up_errors(self) -> list[int] | None:
        """How far the pen stage's step count was off at each pen-up since start_line_check()
        (steps; more than 2 = lost steps). None when the firmware does not report it."""
        with self._lock:
            if self._pen_up_count is None:
                return None
            return list(self._pen_ups or [])

    def stop_line_check(self) -> list[dict]:
        with self._lock:
            out, self._line_checks = self._line_checks or [], None
        return out

    def stop_motion(self) -> None:
        # Send each a few times: cmd_vel is best effort, and a lost pen-up would leave ink.
        for _ in range(3):
            self._vel_pub.publish(self._Twist())
            self._pen_pub.publish(self._Int32(data=PEN_UP))
            time.sleep(0.02)

    def publish_job_state(self, state: dict) -> None:
        self._state_pub.publish(self._String(data=json.dumps(state)))
