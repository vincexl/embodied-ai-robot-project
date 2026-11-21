"""RosRobotIO against real rclpy topics (inside the container only, own ROS_DOMAIN_ID).
SF-5: stop publishes pen up (0) on /pico/pen/cmd and a zero /pico/cmd_vel.
AG-7: /job/state is published as JSON. The pose comes from /odometry/global as is
(map = drawing frame, no dock offset). Claude-written (2026-11-20)."""
import json
import math
import time

import pytest

rclpy = pytest.importorskip("rclpy")


def _spin_until(node, cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end and not cond():
        rclpy.spin_once(node, timeout_sec=0.05)
    return cond()


@pytest.fixture(scope="module")
def ros():
    from robot_io import RosRobotIO
    io = RosRobotIO("test_rosa_line_agent")
    peer = rclpy.create_node("test_peer")
    yield io, peer
    peer.destroy_node()


def test_stop_lifts_pen_and_zeroes_velocity(ros):
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import Int32
    io, peer = ros
    pens, vels = [], []
    peer.create_subscription(Int32, "/pico/pen/cmd", lambda m: pens.append(m.data),
                             QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    peer.create_subscription(Twist, "/pico/cmd_vel", lambda m: vels.append(m), qos_profile_sensor_data)
    time.sleep(0.5)                                        # discovery
    io.stop_motion()
    assert _spin_until(peer, lambda: pens and vels)
    assert set(pens) == {0}
    assert all(v.linear.x == 0.0 and v.angular.z == 0.0 for v in vels)


def test_job_state_is_json(ros):
    from std_msgs.msg import String
    io, peer = ros
    got = []
    peer.create_subscription(String, "/job/state", lambda m: got.append(json.loads(m.data)), 10)
    time.sleep(0.5)
    io.publish_job_state({"plan": "p", "current_line": "L1"})
    assert _spin_until(peer, lambda: got)
    assert got[-1]["current_line"] == "L1"


def test_pose_status_objects_are_read(ros):
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Int32MultiArray, String
    io, peer = ros
    odom = peer.create_publisher(Odometry, "/odometry/global", 10)
    status = peer.create_publisher(Int32MultiArray, "/pico/drive/status", 10)
    objs = peer.create_publisher(String, "/objects/unexpected", 10)
    time.sleep(0.5)
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = 1.25, 0.75
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.0001
    for _ in range(5):
        odom.publish(msg)
        status.publish(Int32MultiArray(data=[0, 12100, 0, 0]))
        objs.publish(String(data=json.dumps([{"id": "o", "x": 1, "y": 1, "size_m": 0.2,
                                               "moving": False, "distance_m": 0.4}])))
        time.sleep(0.1)
    assert _spin_until(peer, lambda: io.pose() and io.status() and io.objects()[1] is not None)
    pose = io.pose()
    assert (pose["x"], pose["y"], pose["heading_deg"]) == (1.25, 0.75, 90.0)
    assert pose["std_m"] == 0.01
    assert io.status()["battery_mv"] == 12100
    assert io.objects()[0][0]["id"] == "o"


def test_line_summary_and_safety_status_are_read(ros):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    io, peer = ros
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    summary = peer.create_publisher(String, "/line_check/summary", latched)
    safety = peer.create_publisher(String, "/safety/status", 10)
    time.sleep(0.5)
    for _ in range(3):
        summary.publish(String(data=json.dumps({"present_fraction": 0.98})))
        safety.publish(String(data=json.dumps({"stop": True, "reason": "person", "person_clear_in_s": 2.5})))
        time.sleep(0.1)
    assert _spin_until(peer, lambda: io.line_summary()[0] and io.safety_status()[0])
    assert io.line_summary()[0]["present_fraction"] == 0.98
    assert io.safety_status()[0]["person_clear_in_s"] == 2.5
