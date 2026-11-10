"""ROSA tools that drive the real car through the localization stack.

Claude-written (Nov 9, 2026). The motion code is Mover from
project/localization/scripts/move_test.py, reused unchanged: straight moves and
turns steered by the EKF, coast compensation, and the check that refuses
/odometry/global when no lidar scans arrive. This file adds the agent-facing
tools, the conversion to the floor-plan (drawing) frame, and safety checks.

Frames: the EKF starts at (0, 0, 0) where the car was when localization was
launched. CAR_DOCK says where that start pose is on the drawing, so every pose
and goal the agent sees is in drawing coordinates (meters), the same frame as
the floorplan MCP server.

Settings (environment variables):
    CAR_FEEDBACK        estimate to steer by (default /odometry/global, lidar EKF;
                        /odometry/filtered = wheels + IMU only)
    CAR_DOCK            start pose on the drawing: "x,y,heading_deg" (default 3.0,6.75,0)
    CAR_MAX_MOVE_M      longest single move a tool may make (default 3.0 m)
    CAR_LOW_BATTERY_MV  refuse to drive below this battery voltage (default 11000 mV)

Needs, in the rosa-ros2 container: the micro-ROS agent with the car connected,
and launch/localization.launch.py running (plus the lidar node for /odometry/global).
"""
import math
import os
import sys
import threading
import time
from pathlib import Path

import rclpy
from langchain_core.tools import tool
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Int32MultiArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "localization" / "scripts"))
from move_test import Mover, local_change  # noqa: E402
from transforms import distance_and_bearing, robot_to_world, world_to_robot, wrap_angle  # noqa: E402

FEEDBACK_TOPIC = os.environ.get("CAR_FEEDBACK", "/odometry/global")
_dock = [float(v) for v in os.environ.get("CAR_DOCK", "3.0,6.75,0").split(",")]
DOCK = (_dock[0], _dock[1], math.radians(_dock[2]))
MAX_MOVE_M = float(os.environ.get("CAR_MAX_MOVE_M", "3.0"))
LOW_BATTERY_MV = int(os.environ.get("CAR_LOW_BATTERY_MV", "11000"))
GOTO_TOL_M = 0.05               # go_to_point re-aims while farther than this from the goal
GOTO_TRIES = 3
STATUS_MAX_AGE_S = 3.0         # the Pico publishes drive status at least once a second
STATUS_NAMES = {0: "stopped", 1: "driving", 2: "timeout"}


class _Car(Mover):
    """Mover plus the Pico's drive status and battery voltage."""

    def __init__(self):
        super().__init__(node_name="rosa_car_tools", feedback_topic=FEEDBACK_TOPIC)
        self.status = None                      # (status code, battery mV, receive time)
        self.moving = threading.Lock()          # one move at a time
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self._on_status, 10)

    def _on_status(self, msg):
        if len(msg.data) >= 2:
            self.status = (int(msg.data[0]), int(msg.data[1]), time.time())


_car = None
_car_lock = threading.Lock()


def _get_car() -> _Car:
    """Start the ROS node on first use and wait until the estimate is publishing."""
    global _car
    with _car_lock:
        if _car is None:
            if not rclpy.ok():
                rclpy.init()
            car = _Car()
            executor = SingleThreadedExecutor()
            executor.add_node(car)
            threading.Thread(target=executor.spin, daemon=True).start()
            try:
                car.wait_for_odom()             # raises with the reason if it can't
            except Exception:
                executor.shutdown()
                car.destroy_node()
                raise
            _car = car
    return _car


def to_drawing(pose):
    """EKF pose (x, y, heading rad) -> drawing frame."""
    x, y = robot_to_world(DOCK, pose[0], pose[1])
    return x, y, wrap_angle(DOCK[2] + pose[2])


def to_estimate(x, y):
    """Drawing point -> EKF frame."""
    return world_to_robot(DOCK, x, y)


def _pose_dict(car) -> dict:
    x, y, heading = to_drawing(car.pose())
    return {"x": round(x, 3), "y": round(y, 3), "heading_deg": round(math.degrees(heading), 1),
            "frame": "drawing", "estimate": FEEDBACK_TOPIC}


def _not_ready(car):
    """Why the car must not drive now, or None."""
    if car.status is None or time.time() - car.status[2] > STATUS_MAX_AGE_S:
        return (f"no /pico/drive/status in the last {STATUS_MAX_AGE_S:.0f} s; "
                "is the Pico connected to the micro-ROS agent?")
    if car.status[1] < LOW_BATTERY_MV:
        return (f"battery {car.status[1] / 1000:.2f} V is below "
                f"{LOW_BATTERY_MV / 1000:.2f} V; charge it before driving")
    return None


def _drive(action):
    """Run one move with the checks every motion tool shares. Returns a result dict."""
    try:
        car = _get_car()
    except Exception as exc:
        return {"error": f"car not available: {exc}"}
    reason = _not_ready(car)
    if reason:
        return {"error": reason}
    if not car.moving.acquire(blocking=False):
        return {"error": "another move is still running"}
    try:
        start = car.pose()
        action(car)
        time.sleep(0.5)                          # let the car settle before measuring
        forward, left, turned = local_change(start, car.pose())
        return {"moved_forward_m": round(forward, 3), "moved_left_m": round(left, 3),
                "turned_deg": round(turned, 1), "pose": _pose_dict(car)}
    except Exception as exc:
        car.stop()
        return {"error": f"move failed, car stopped: {exc}"}
    finally:
        car.moving.release()


# ── Tools ─────────────────────────────────────────────────────────────────
@tool
def get_robot_pose() -> dict:
    """Current car position and heading in the drawing frame (meters, degrees,
    counter-clockwise from +x), from the localization estimate."""
    try:
        return _pose_dict(_get_car())
    except Exception as exc:
        return {"error": f"car not available: {exc}"}


@tool
def get_car_status() -> dict:
    """Drive state (stopped / driving / timeout) and battery voltage reported by the car,
    and whether it is ready to drive."""
    try:
        car = _get_car()
    except Exception as exc:
        return {"error": f"car not available: {exc}"}
    if car.status is None:
        return {"ready": False, "reason": _not_ready(car)}
    code, mv, stamp = car.status
    reason = _not_ready(car)
    return {"drive": STATUS_NAMES.get(code, f"unknown ({code})"), "battery_v": round(mv / 1000, 2),
            "age_s": round(time.time() - stamp, 1), "ready": reason is None, "reason": reason}


@tool
def drive_straight(meters: float) -> dict:
    """Drive straight, holding the current heading. Positive = forward, negative = backward.
    At most CAR_MAX_MOVE_M (3 m by default) per call. Returns the measured motion and end pose."""
    if abs(meters) > MAX_MOVE_M:
        return {"error": f"{meters} m is longer than the {MAX_MOVE_M} m limit for one move"}
    return _drive(lambda car: car.straight(meters))


@tool
def turn_in_place(degrees: float) -> dict:
    """Turn on the spot. Positive = left (counter-clockwise), negative = right.
    Between -180 and 180 degrees. Returns the measured turn and end pose."""
    if abs(degrees) > 180:
        return {"error": "turn must be between -180 and 180 degrees"}
    return _drive(lambda car: car.turn(math.radians(degrees)))


@tool
def go_to_point(x: float, y: float) -> dict:
    """Turn toward a point in the drawing frame (meters) and drive to it.
    Refuses points farther than CAR_MAX_MOVE_M; the operator must lead the car closer."""
    try:
        car = _get_car()
    except Exception as exc:
        return {"error": f"car not available: {exc}"}
    gx, gy = to_estimate(x, y)
    distance, _ = distance_and_bearing(car.pose(), gx, gy)
    if distance > MAX_MOVE_M:
        return {"error": f"({x}, {y}) is {distance:.2f} m away, over the {MAX_MOVE_M} m limit; "
                         "ask the operator to lead the car closer",
                "pose": _pose_dict(car)}

    def action(c):
        # Turn, then drive. A leftover heading error of 1 degree puts the car about
        # 2 cm off per meter, so re-aim and drive the rest, up to GOTO_TRIES times.
        for _ in range(GOTO_TRIES):
            remaining, bearing = distance_and_bearing(c.pose(), gx, gy)
            if remaining <= GOTO_TOL_M:
                break
            c.turn(bearing)
            time.sleep(0.3)
            remaining, _ = distance_and_bearing(c.pose(), gx, gy)
            c.straight(remaining)
            time.sleep(0.3)

    result = _drive(action)
    if "pose" in result and "error" not in result:
        result["miss_m"] = round(math.hypot(result["pose"]["x"] - x, result["pose"]["y"] - y), 3)
    return result


@tool
def stop_robot() -> dict:
    """Stop the car immediately."""
    try:
        car = _get_car()
    except Exception as exc:
        return {"error": f"car not available: {exc}"}
    car.stop()
    return {"stopped": True, "pose": _pose_dict(car)}


CAR_TOOLS = [get_robot_pose, get_car_status, drive_straight, turn_in_place, go_to_point, stop_robot]
