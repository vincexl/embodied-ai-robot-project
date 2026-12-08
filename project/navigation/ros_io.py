"""ROS 2 side of the navigation package: RobotIO over topics, and plan markers.

Claude-written (2026-11-20). Used by api.Navigator (in the agent's process) and by
nodes/executor_node.py. Same topics in sim and on the car (RW-3, section 6.1).

Subscribes  /odometry/global        nav_msgs/Odometry   map pose of base_link
            /localization/health    std_msgs/String     JSON from the localizer
            /pico/drive/status      Int32MultiArray     [drive, battery_mV, pen_state, pen_position]
            /safety/stop            std_msgs/Bool       latched, 5 Hz; true OR silent > 1 s = stop
            /line_check/missing     std_msgs/Bool       latched; true while drawing = stop
Publishes   /pico/cmd_vel           geometry_msgs/Twist
            /pico/pen/cmd           std_msgs/Int32      reliable
            /job/path               nav_msgs/Path       base_link path of the current motion
"""
from __future__ import annotations

import json
import math
import os
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Bool, Int32, Int32MultiArray, String
from visualization_msgs.msg import Marker, MarkerArray

from .geometry import Point, Pose

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def safety_reason_text(reason: str) -> str:
    """W4's /safety/status reason, or the old wording when the detector gave none."""
    return reason or "object in the path"


def stop_reason_after(status: dict, last: str) -> str:
    """The reason to report for a stop, after one /safety/status message: that message's reason
    when it asks for a stop, else the reason of the last one that did. /safety/stop (Bool) and
    /safety/status (String) are separate topics, so the executor can still see the Bool true
    after a short stop has already cleared on /safety/status; it must then report why it
    stopped, not "clear" (dry run 10, 2026-11-27: "safety stop: /safety/stop is true (clear)")."""
    return str(status.get("reason") or "") if status.get("stop") else last


class RosRobotIO:
    """executor.RobotIO on ROS topics. Times are wall-clock monotonic (works with sim time too)."""

    def __init__(self, node: Node, low_battery_mv: int = 11000, status_max_age_s: float = 3.0,
                 safety_max_silence_s: float = 1.0, require_safety: bool = True,
                 pose_max_age_s: float = 0.5) -> None:
        self.node = node
        self.lock = threading.Lock()
        self.low_battery_mv = low_battery_mv
        self.status_max_age_s = status_max_age_s
        self.safety_max_silence_s = safety_max_silence_s
        self.require_safety = require_safety
        self.pose_max_age_s = pose_max_age_s
        self._pose: tuple[Pose, float] | None = None
        self._health: tuple[dict, float] | None = None
        self._status: tuple[list[int], float] | None = None
        self._safety: tuple[bool, float] | None = None
        self._missing = False
        self._safety_reason = ""        # reason of the last /safety/status that asked for a stop (W7)
        self._checked_path: str | None = None   # path_stamp of the last /safety/status; None = it
        #                                         has none (a detector from before 2026-11-28)
        self.agent_stop: str | None = None
        self.cmd_pub = node.create_publisher(Twist, "/pico/cmd_vel", 10)
        self.pen_pub = node.create_publisher(Int32, "/pico/pen/cmd", 10)   # default QoS = reliable
        self.path_pub = node.create_publisher(Path, "/job/path", LATCHED)
        node.create_subscription(Odometry, "/odometry/global", self._on_pose, 10)
        node.create_subscription(String, "/localization/health", self._on_health, 10)
        node.create_subscription(Int32MultiArray, "/pico/drive/status", self._on_status,
                                 qos_profile_sensor_data)   # the Pico sends it best effort
        node.create_subscription(Bool, "/safety/stop", self._on_safety, LATCHED)
        node.create_subscription(Bool, "/line_check/missing", self._on_missing, LATCHED)
        node.create_subscription(String, "/safety/status", self._on_safety_status, 10)

    # callbacks
    def _on_pose(self, m: Odometry) -> None:
        p = m.pose.pose
        with self.lock:
            self._pose = ((p.position.x, p.position.y, yaw_of(p.orientation)), time.monotonic())

    def _on_health(self, m: String) -> None:
        try:
            d = json.loads(m.data)
        except ValueError:
            return
        with self.lock:
            self._health = (d, time.monotonic())

    def _on_status(self, m: Int32MultiArray) -> None:
        with self.lock:
            self._status = (list(m.data), time.monotonic())

    def _on_safety(self, m: Bool) -> None:
        with self.lock:
            self._safety = (bool(m.data), time.monotonic())

    def _on_safety_status(self, m: String) -> None:
        try:
            d = json.loads(m.data)
            with self.lock:
                self._safety_reason = stop_reason_after(d, self._safety_reason)
                self._checked_path = d.get("path_stamp")
        except (ValueError, AttributeError):
            pass

    def _on_missing(self, m: Bool) -> None:
        self._missing = bool(m.data)

    # RobotIO
    def now(self) -> float:
        return time.monotonic()

    def sleep(self, dt: float) -> None:
        time.sleep(dt)

    def pose(self) -> Pose | None:
        with self.lock:
            if self._pose is None or time.monotonic() - self._pose[1] > self.pose_max_age_s:
                return None
            return self._pose[0]

    def health(self) -> dict | None:
        with self.lock:
            return None if self._health is None else dict(self._health[0])

    def loc_age(self) -> float:
        with self.lock:
            if self._health is None:
                return float("inf")
            d, t = self._health
        age = d.get("last_update_age_s")
        return float("inf") if age is None else float(age) + (time.monotonic() - t)

    def loc_sigma_xy(self) -> float:
        h = self.health()
        return float("inf") if h is None else float(h.get("sigma_xy_m", float("inf")))

    def loc_state(self) -> str:
        with self.lock:
            if self._health is None:
                return "no /localization/health"
            if time.monotonic() - self._health[1] > 1.5:
                return "localizer silent"
            return str(self._health[0].get("state", "unknown"))

    def cmd(self, v: float, w: float) -> None:
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def pen(self, cmd: int) -> None:
        # second guard for the dry run (see executor.py): pen-down (1) is never published
        if int(cmd) == 1 and os.environ.get("PEN_DRY_RUN", "") in ("1", "true", "yes"):
            return
        self.pen_pub.publish(Int32(data=int(cmd)))

    def pen_state(self) -> int | None:
        with self.lock:
            if self._status is None or len(self._status[0]) < 3:
                return None
            return int(self._status[0][2])

    def stop_requested(self) -> str | None:
        if self.agent_stop:
            return self.agent_stop
        if not self.require_safety:
            return None
        with self.lock:
            s = self._safety
        if s is None:
            return "no /safety/stop received (the object detector is not running)"
        if time.monotonic() - s[1] > self.safety_max_silence_s:
            return f"/safety/stop silent for {time.monotonic() - s[1]:.1f} s"
        if not s[0]:
            return None
        # The detector also stops for "no lidar scans" or "no fresh map pose": say which.
        with self.lock:
            reason = self._safety_reason
        return f"/safety/stop is true ({safety_reason_text(reason)})"

    def line_missing(self) -> bool:
        return self._missing

    def line_camera_active(self) -> bool:
        """True when a line check node is running (it publishes /line_check/summary): the
        executor then rolls on after each line so the camera sees the line's end."""
        return self.node.count_publishers("/line_check/summary") > 0

    def drive_problem(self) -> str | None:
        with self.lock:
            st = self._status
        if st is None or time.monotonic() - st[1] > self.status_max_age_s:
            return f"no /pico/drive/status in the last {self.status_max_age_s:.0f} s"
        if len(st[0]) >= 2 and st[0][1] < self.low_battery_mv:
            return f"battery {st[0][1] / 1000:.2f} V is below {self.low_battery_mv / 1000:.2f} V"
        return None

    def route_checked(self, token: str) -> bool | None:
        """Has the detector checked the path with this token? None: it does not say."""
        with self.lock:
            return None if self._checked_path is None else self._checked_path == token

    def publish_path(self, points: list[Point], heading: float | None = None) -> str:
        """The path of the next move. One point and a heading: a turn in place to it."""
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        for x, y in points:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            h = heading or 0.0
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            msg.poses.append(ps)
        self.path_pub.publish(msg)
        return f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"


def _marker(mid: int, ns: str, kind: int, rgba, scale: float, stamp) -> Marker:
    m = Marker()
    m.header.frame_id = "map"
    m.header.stamp = stamp
    m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
    m.scale.x = m.scale.y = m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    m.pose.orientation.w = 1.0
    return m


def _pt(x: float, y: float, z: float = 0.0):
    from geometry_msgs.msg import Point as P
    return P(x=float(x), y=float(y), z=float(z))


def plan_markers(plan: dict, mission, stamp) -> MarkerArray:
    """/job/plan: lines to draw (green), transits (grey), approaches (yellow), pen down (red),
    pen up (blue), unplannable lines (thick red), labels."""
    arr = MarkerArray()
    clear = Marker()
    clear.action = Marker.DELETEALL
    arr.markers.append(clear)
    k = 0
    for order, job in enumerate(plan["jobs"], 1):
        for st in job["strokes"]:
            d = st["draw"]
            for ns, kind, rgba, sc, pts in (
                    ("draw", Marker.LINE_LIST, (0.0, 0.8, 0.0, 1.0), 0.006, [d["pen_start"], d["pen_end"]]),
                    ("approach", Marker.LINE_LIST, (1.0, 0.85, 0.0, 0.9), 0.003,
                     [st["approach"]["base_start"], st["approach"]["base_end"]]),
                    ("transit", Marker.LINE_STRIP, (0.5, 0.5, 0.5, 0.8), 0.003, st["transit"]["path"])):
                if len(pts) < 2:
                    continue
                k += 1
                m = _marker(k, ns, kind, rgba, sc, stamp)
                m.points = [_pt(*p) for p in pts]
                arr.markers.append(m)
            for ns, rgba, p in (("pen_down", (1.0, 0.0, 0.0, 1.0), d["pen_start"]),
                                ("pen_up", (0.0, 0.3, 1.0, 1.0), d["pen_end"])):
                k += 1
                m = _marker(k, ns, Marker.SPHERE, rgba, 0.02, stamp)
                m.pose.position = _pt(*p)
                arr.markers.append(m)
            k += 1
            m = _marker(k, "label", Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), 0.05, stamp)
            m.pose.position = _pt(d["pen_start"][0], d["pen_start"][1], 0.05)
            m.text = f"{order}. {job['line_id']}"
            arr.markers.append(m)
    for u in plan["unplannable"]:
        ln = mission.line(u["line_id"])
        if ln is None:
            continue
        k += 1
        m = _marker(k, "unplannable", Marker.LINE_STRIP, (1.0, 0.0, 0.0, 1.0), 0.012, stamp)
        m.points = [_pt(*p) for p in ln.points]
        arr.markers.append(m)
    return arr
