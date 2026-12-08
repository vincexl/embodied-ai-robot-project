"""The detector node's side of the route check (Claude-written, 2026-11-28): which route it says
it has checked, and when it stops saying so. The node's own callbacks, called directly; no car."""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

import pytest

os.environ.update(ROS_DOMAIN_ID="77", ROS_LOCALHOST_ONLY="1")       # never the car's domain
rclpy = pytest.importorskip("rclpy")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Odometry, Path as PathMsg  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402


class Sent(list):
    def publish(self, m):
        self.append(m)


@pytest.fixture
def node():
    if not rclpy.ok():
        rclpy.init()
    from object_detector_node import ObjectDetectorNode
    n = ObjectDetectorNode()
    n.order = []
    n.pub_objects, n.pub_stop, n.pub_status = Sent(), Sent(), Sent()
    n.pub_stop.publish = lambda m: n.order.append(("stop", m.data))
    n.pub_status.publish = lambda m: n.order.append(("status", json.loads(m.data)))
    yield n
    n.destroy_node()


def path(n, stamp, *pts):
    m = PathMsg()
    m.header.stamp.sec = stamp
    for x, y in pts:
        ps = PoseStamped()
        ps.pose.position.x, ps.pose.position.y = x, y
        ps.pose.orientation.w = 1.0
        m.poses.append(ps)
    n.on_path(m)


def scan(n, k=1, ranges=None):
    for _ in range(k):
        now = n.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp = now
        o.pose.pose.orientation.w = 1.0
        n.on_pose(o)
        s = LaserScan()
        s.header.stamp = now
        s.angle_min, s.angle_increment = -3.14159, 2 * 3.14159 / 720
        s.ranges = list(ranges or [float("inf")] * 720)
        n.on_scan(s)
    return last(n)


def last(n):
    return [d for k, d in n.order if k == "status"][-1]


def test_a_route_counts_as_checked_only_after_three_scans(node):
    path(node, 7, (0.0, 0.0), (1.0, 0.0))
    assert [scan(node)["path_stamp"] for _ in range(4)] == ["", "", "7.000000000", "7.000000000"]


def test_a_new_route_is_not_checked_by_the_old_ones_scans(node):
    path(node, 7, (0.0, 0.0), (1.0, 0.0))
    scan(node, 5)
    path(node, 8, (0.0, 0.0), (0.0, 1.0))
    assert [scan(node)["path_stamp"] for _ in range(3)] == ["7.000000000", "7.000000000", "8.000000000"]


def test_blind_means_not_checked_until_three_new_scans(node):
    path(node, 7, (0.0, 0.0), (1.0, 0.0))
    scan(node, 5)
    node.scan_timeout_s = -1.0                  # the last scan is now too old
    node.heartbeat()
    s = last(node)
    assert s["stop"] is True and s["path_stamp"] == ""
    assert [scan(node)["path_stamp"] for _ in range(3)] == ["", "", "7.000000000"]


def test_the_stop_goes_out_before_the_answer(node):
    path(node, 7, (0.0, 0.0), (1.0, 0.0))
    node.stop = False
    node.order.clear()
    scan(node, 4, [0.35] * 720)                 # something all round, on the route
    i = next(i for i, (k, d) in enumerate(node.order) if (k, d) == ("stop", True))
    j = next(j for j, (k, d) in enumerate(node.order) if k == "status" and d["path_stamp"])
    assert i < j


@pytest.mark.parametrize("pts, word", [([(0, 0), (1, 0)], "route"), ([(0, 0)], "turn"), ([], "straight ahead")])
def test_says_what_it_is_checking(node, pts, word):
    path(node, 7, *[(float(x), float(y)) for x, y in pts])
    assert scan(node)["checking"] == word
