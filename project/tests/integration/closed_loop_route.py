"""Closed loop: the real object detector node and the real navigation executor drive a simulated
car (Claude-written, 2026-11-28, after take edge1b).

The car is a kinematic model that turns /pico/cmd_vel into /odometry/global, /scan (ray cast
against the map and the test's objects), /localization/health and /pico/drive/status. Everything
else is the real code over real ROS topics. Always ROS domain 77 on localhost, pen up: it cannot
reach the car.

    python3 closed_loop_route.py [--project /workspace/project] [--detector <project>] [case ...]

--project runs another copy of the code (a baseline); --detector takes only the detector from it.
Prints one JSON line per case; what each must give is in test_route_check.py.
"""
from __future__ import annotations

import argparse
import atexit
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

os.environ.update(ROS_DOMAIN_ID="77", ROS_LOCALHOST_ONLY="1", PEN_DRY_RUN="1")
p = argparse.ArgumentParser()
p.add_argument("--project", default=str(Path(__file__).resolve().parents[2]))
p.add_argument("--detector")
p.add_argument("--maps", default="/workspace/maps/paper_test/mission.json")
p.add_argument("cases", nargs="*")
args = p.parse_args()
PROJECT, DET = Path(args.project), Path(args.detector or args.project)
sys.path[:0] = [str(PROJECT), str(PROJECT / "perception"), str(PROJECT / "perception/tests/fixtures")]

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data as SENSOR  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Int32, Int32MultiArray, String  # noqa: E402

from perception_lib.geometry import Pose2D, distance_to_rectangle  # noqa: E402
from perception_lib.offsets import load_offsets  # noqa: E402
from synthetic import ANGLE_INC, ANGLE_MIN, scan  # noqa: E402
import numpy as np  # noqa: E402

MISSION = json.loads(Path(args.maps).read_text())
BOXES = [o["polygon"] for o in MISSION["obstacles"]]
ROOM = [[[-1.0, -1.0], [3.0, -1.0], [3.0, 2.0], [-1.0, 2.0]]]
OFF = load_offsets()


class Car(Node):
    def __init__(self):
        super().__init__("fake_car")
        self.x, self.y, self.th = 0.0, 0.0, 0.0
        self.v = self.w = 0.0
        self.cmd_t = 0.0
        self.circles: list = []
        self.hook = None
        self.blind = False
        self.reset_log()
        self.create_subscription(Twist, "/pico/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Int32, "/pico/pen/cmd", lambda m: self.pen.append(m.data), 10)
        self.odom = self.create_publisher(Odometry, "/odometry/global", 10)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", SENSOR)
        self.health = self.create_publisher(String, "/localization/health", 10)
        self.status = self.create_publisher(Int32MultiArray, "/pico/drive/status", 10)
        self.create_timer(0.02, self.step)
        self.create_timer(0.1, self.sense)

    def reset_log(self):
        self.pen: list[int] = []
        self.min_clear, self.moved, self.turned = 9.0, 0.0, 0.0
        self.move_clear = 9.0

    def place(self, x, y, deg, circles):
        self.v = self.w = 0.0
        self.x, self.y, self.th, self.circles = x, y, math.radians(deg), list(circles)
        self.hook, self.blind = None, False
        self.reset_log()

    def on_cmd(self, m):
        self.v, self.w, self.cmd_t = m.linear.x, m.angular.z, time.monotonic()

    def clearance(self) -> float:
        f, best = OFF.footprint, 9.0
        for cx, cy, r in self.circles:
            q = Pose2D(self.x, self.y, self.th).to_robot(np.array([[cx, cy]]))
            best = min(best, float(distance_to_rectangle(q, f.x_min, f.x_max, f.y_min, f.y_max)[0]) - r)
        return best

    def step(self):
        if time.monotonic() - self.cmd_t > 0.5:        # the Pico's command timeout
            self.v = self.w = 0.0
        self.x += self.v * math.cos(self.th) * 0.02
        self.y += self.v * math.sin(self.th) * 0.02
        self.th += self.w * 0.02
        self.moved += abs(self.v) * 0.02
        self.turned += abs(self.w) * 0.02
        c = self.clearance()
        self.min_clear = min(self.min_clear, c)
        if abs(self.v) > 1e-3 or abs(self.w) > 1e-3:
            self.move_clear = min(self.move_clear, c)
        if self.hook:
            self.hook(self)
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = "map"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.th / 2), math.cos(self.th / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.odom.publish(o)

    def sense(self):
        self.health.publish(String(data=json.dumps({"state": "ok", "last_update_age_s": 0.05,
                                                    "sigma_xy_m": 0.002, "corrections": "on"})))
        self.status.publish(Int32MultiArray(data=[1, 12000, 0, 0, 1]))
        if self.blind:
            return
        r = scan(Pose2D(self.x, self.y, self.th), BOXES + ROOM, self.circles, (OFF.lidar.x, OFF.lidar.y), 0.002)
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.angle_min, m.angle_increment = float(ANGLE_MIN), float(ANGLE_INC)
        m.range_min, m.range_max = 0.05, 16.0
        m.ranges = [float(v) for v in r]
        self.scan_pub.publish(m)


rclpy.init()
car = Car()
ex = SingleThreadedExecutor()
ex.add_node(car)
threading.Thread(target=ex.spin, daemon=True).start()


def start_detector():
    return subprocess.Popen([sys.executable, str(DET / "perception/scripts/object_detector_node.py"), "--ros-args",
                             "-p", f"mission_path:={Path(args.maps).parent}", "-p", "use_sim_time:=false"],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


from navigation.api import Navigator  # noqa: E402

START = (1.354, 0.237, 75.8)            # where take edge1b's car stood at 16:53
ON_L4 = (1.195, 0.66, 0.02)             # what it saw, 25 cm left of straight ahead


def line(nav, lid, start, circles, hook=None, settle=1.5, before=None):
    car.place(*start, circles)
    nav.clear_stop()
    nav.restore()
    time.sleep(settle)
    if before:
        before()
        time.sleep(0.5)
    car.reset_log()
    car.hook = hook
    t0 = time.time()
    r = nav.execute_line(lid)
    for _ in range(5):
        time.sleep(0.1)
    return {"status": r["status"], "reason": r["reason"][:150], "turned_deg": round(math.degrees(car.turned)),
            "moved_m": round(car.moved, 3), "clear_m": round(car.move_clear, 3),
            "end": [round(car.x, 3), round(car.y, 3), round(math.degrees(car.th), 1)],
            "pen_down": car.pen.count(1), "t": round(time.time() - t0, 1)}


def case_clear(nav):                    # nothing in the way at all
    return line(nav, "L3", START, [])


def case_edge1b(nav):                   # the take: object on L4, car beside L3 and facing it
    return line(nav, "L3", START, [ON_L4])


def case_turn_past(nav):                # the turn sweeps the nose across an object 45 cm away
    return line(nav, "L3", (1.354, 0.237, 170.0), [ON_L4])


def case_on_route(nav):                 # a real object on L3, over 20 cm from where the car stands
    return line(nav, "L3", START, [(1.74, 0.50, 0.04)])


def case_on_route_far(nav):             # on L3, 1.2 m from where the car starts
    return line(nav, "L3", (0.2, 0.44, 0.0), [(1.66, 0.45, 0.04)])


def case_off_sheet(nav):                # 8 cm past the sheet's edge, where the car overhangs it
    return line(nav, "L3", (1.123, 0.40, 270.0), [(1.123, -0.08, 0.04)])


def case_at_start(nav):                 # a real object on the first leg
    return line(nav, "L3", START, [(1.10, 0.08, 0.04)])


def case_beside_turn(nav):              # inside the circle the corners sweep plus 20 cm
    th = math.radians(75.8)             # 0.33 m to the left of base_link: 25 cm beside the body
    return line(nav, "L3", START, [(1.354 - 0.36 * math.sin(th), 0.237 + 0.36 * math.cos(th), 0.03)])


def case_appears_in_turn(nav):
    def hook(c):
        if c.turned > 0.5 and not c.circles:
            c.circles = [(c.x + 0.33 * math.cos(c.th + 2.2), c.y + 0.33 * math.sin(c.th + 2.2), 0.03)]
            c.move_clear = 9.0
    return line(nav, "L3", START, [], hook)


def case_appears_on_leg(nav):           # steps onto the line while the car drives it
    def hook(c):
        if c.moved > 0.45 and not c.circles:
            c.circles = [(c.x + 0.50 * math.cos(c.th), c.y + 0.50 * math.sin(c.th), 0.05)]
    return line(nav, "L3", START, [], hook)


def _around(nav, circles, hook=None):
    """The operator answered "plan around" for an object at (1.00, 0.40): it blocks the direct
    way to L3, and the planner knows a way round (through (0.48, 0.10))."""
    return line(nav, "L3", (0.5, 0.44, 0.0), circles, hook, before=lambda: nav.add_obstacles(
        [{"id": "unexpected:U1", "x": 1.0, "y": 0.4, "size_m": 0.08}]))


def case_not_around(nav):               # before that answer: the direct way is blocked
    return line(nav, "L3", (0.5, 0.44, 0.0), [(1.0, 0.4, 0.04)])


def case_around(nav):                   # the object stays where it was accepted
    return _around(nav, [(1.0, 0.4, 0.04)])


def case_around_walks(nav):             # it moves onto the new route while the car drives
    def hook(c):
        if c.moved > 0.55 and c.circles[0][0] == 1.0:      # eastbound, so it lands on the sheet
            c.circles = [(c.x + 0.50 * math.cos(c.th), c.y + 0.50 * math.sin(c.th), 0.04)]
    return _around(nav, [(1.0, 0.4, 0.04)], hook)


def case_around_second(nav):            # someone steps in next to it, onto the new route
    def hook(c):
        if c.moved > 0.55 and len(c.circles) == 1:
            c.circles = c.circles + [(c.x + 0.50 * math.cos(c.th), c.y + 0.50 * math.sin(c.th), 0.05)]
    return _around(nav, [(1.0, 0.4, 0.04)], hook)


def case_retry(nav):                    # stopped by an object, it goes away, retry from there
    first = line(nav, "L3", START, [(1.62, 0.43, 0.04)])      # inside its 20 cm: refused
    car.circles = []
    time.sleep(1.0)
    r = nav.execute_line("L3")
    return {**first, "first": first["status"], "status": r["status"], "reason": r["reason"][:150]}


def case_other_line(nav):               # stopped for an object on L3; L1 is elsewhere and free
    line(nav, "L3", START, [(1.74, 0.50, 0.04)])
    car.reset_log()
    r = nav.execute_line("L1")
    return {"status": r["status"], "reason": r["reason"][:150], "clear_m": round(car.move_clear, 3),
            "pen_down": car.pen.count(1), "moved_m": round(car.moved, 3)}


def case_stop_latched(nav):             # a stop asked for before the move stays in force
    nav_stop = lambda: nav.stop("test")
    return line(nav, "L3", START, [], before=nav_stop)


def case_blind(nav):                    # the lidar stops just before the line
    def go():
        car.blind = True
        time.sleep(2.0)
    return line(nav, "L3", START, [], before=go)


def case_detector_dies(nav):
    def go():
        DETECTOR[0].kill()
        DETECTOR[0].wait()
    return line(nav, "L3", START, [], before=go)


DETECTOR = [None]


def kill_detector():
    if DETECTOR[0] is not None and DETECTOR[0].poll() is None:
        DETECTOR[0].send_signal(signal.SIGINT)      # cleanly, so it leaves the ROS graph at once
        try:
            DETECTOR[0].wait(5)
        except subprocess.TimeoutExpired:
            DETECTOR[0].kill()
        DETECTOR[0].wait()


atexit.register(kill_detector)
CASES = {k[5:]: v for k, v in list(globals().items()) if k.startswith("case_")}
for name in args.cases or CASES:
    # a detector left over from another run would answer for the one under test (it did once)
    if car.count_publishers("/safety/stop"):
        print(json.dumps({"case": name, "status": "error", "reason": "another detector is running"}))
        break
    DETECTOR[0] = start_detector()
    try:
        nav = Navigator(args.maps)
        time.sleep(2.5)
        assert car.count_publishers("/safety/stop") == 1, "not exactly one detector"
        out = CASES[name](nav)
    except Exception as exc:
        out = {"status": "error", "reason": repr(exc)}
    print(json.dumps({"case": name, **out}), flush=True)
    car.hook = None
    nav.node.destroy_node()
    kill_detector()
    for _ in range(400):                    # a killed node stays in the graph for a while
        if not car.count_publishers("/safety/stop"):
            break
        time.sleep(0.1)
kill_detector()
sys.stdout.flush()
os._exit(0)
