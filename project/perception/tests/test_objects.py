"""Tests for the unexpected-object detector (SF-1 to SF-4).

Claude-written (2026-11-20). Synthetic 720-bin scans from a ray caster against
the fixture mission's boxes, a room wall outside the drawing bounds, and
round objects (a box stand-in, a person's legs/torso at beam height).
"""

import json
import math
import time
from pathlib import Path

import numpy as np
import pytest

from perception_lib.geometry import Pose2D, load_mission
from perception_lib.objects import DetectorConfig, UnexpectedObjectDetector
from perception_lib.offsets import load_offsets
from perception_lib.safety_budget import Budget
from synthetic import ANGLE_INC, ANGLE_MIN, scan

FIXTURE = Path(__file__).parent / "fixtures" / "mission_paper.json"
MISSION = load_mission(FIXTURE)
DATA = json.loads(FIXTURE.read_text())
BOXES = [o["polygon"] for o in DATA["obstacles"]]
# A room wall outside the paper: it must be ignored (outside the bounds).
ROOM = [[[-0.6, -0.6], [2.6, -0.6], [2.6, 2.1], [-0.6, 2.1]]]
OFF = load_offsets()          # W2's CAD: project/sim/robot/cad_offsets.yaml
START = Pose2D(0.5, 0.75, 0.0)


def make_detector(**kw) -> UnexpectedObjectDetector:
    return UnexpectedObjectDetector(MISSION, OFF.lidar, OFF.footprint, DetectorConfig(**kw))


def run(det, pose_true, circles, t, pose_est=None, path=None, rng=None, noise=0.0):
    r = scan(pose_true, BOXES + ROOM, circles, (OFF.lidar.x, OFF.lidar.y), noise, rng=rng)
    est = pose_est or pose_true
    return det.process_scan(t, r, ANGLE_MIN, ANGLE_INC, est, t, path)


def test_object_on_path_confirmed_after_three_scans_at_right_position():
    det = make_detector()
    obj = (1.0, 0.75, 0.05)           # 0.4 m ahead of the front of the footprint
    outs = [run(det, START, [obj], 0.1 * k) for k in range(4)]
    assert outs[0].objects == [] and outs[1].objects == []
    assert not outs[0].stop and not outs[1].stop
    assert len(outs[2].objects) == 1 and outs[2].stop
    o = outs[2].objects[0]
    assert set(o) == {"id", "x", "y", "size_m", "moving", "distance_m"}
    # x, y = centroid of the returns, i.e. of the visible face. For a round
    # object that is pi/4 * r in front of its center.
    visible = (obj[0] - math.pi / 4 * obj[2], obj[1])
    err = math.hypot(o["x"] - visible[0], o["y"] - visible[1])
    print(f"map position error vs visible-face centroid: {err * 1000:.1f} mm")
    assert err < 0.01
    assert o["moving"] is False
    assert o["distance_m"] == pytest.approx(1.0 - 0.05 - START.x - OFF.footprint.x_max, abs=0.02)
    assert 0.04 < o["size_m"] < 0.11
    assert outs[3].objects[0]["id"] == o["id"]   # same track next scan


def test_static_box_not_moving_while_robot_drives_toward_it():
    det = make_detector()
    obj = (1.2, 0.75, 0.06)
    for k in range(10):
        pose = Pose2D(0.5 + 0.015 * k, 0.75, 0.0)     # 0.15 m/s, 10 Hz
        out = run(det, pose, [obj], 0.1 * k)
    assert out.objects and out.objects[0]["moving"] is False


def test_mapped_boxes_with_localization_error_are_not_flagged():
    rng = np.random.default_rng(1)
    det = make_detector()
    for k in range(20):
        true = Pose2D(0.5 + 0.01 * k, 0.75, math.radians(5 * k))   # spin to see all boxes
        # Estimate 3 cm and 1 degree off the truth, plus 5 mm range noise.
        est = Pose2D(true.x + 0.03, true.y - 0.02, true.yaw + math.radians(1.0))
        out = run(det, true, [], 0.1 * k, pose_est=est, rng=rng, noise=0.005)
        assert out.objects == [], f"scan {k}: {out.objects}"
        assert not out.stop


def test_object_outside_corridor_ignored_unless_inside_margin():
    det = make_detector()
    far_side = (1.0, 1.15, 0.05)      # 0.4 m left of the path: outside the corridor
    for k in range(6):
        out = run(det, START, [far_side], 0.1 * k)
        assert out.objects == [] and not out.stop
    # Beside the robot, behind the axle (so not "ahead"), 15 cm from the
    # footprint: inside the 20 cm margin.
    det = make_detector()
    y_edge = 0.75 + OFF.footprint.y_max
    near_side = (START.x - 0.06, y_edge + 0.15 + 0.05, 0.05)
    out = run(det, START, [near_side], 0.0)
    assert len(out.objects) == 1 and out.stop, "margin objects stop on the first scan"
    assert out.objects[0]["distance_m"] == pytest.approx(0.15, abs=0.02)
    assert out.reason == "object inside 20 cm margin"


def test_corridor_is_footprint_plus_20cm():
    """SF-1 as revised on 2026-11-21: the corridor is as wide as the SF-4 margin."""
    half = OFF.footprint.half_width
    for lateral, reported in ((half + 0.17, True), (half + 0.23, False)):
        det = make_detector()
        r = 0.03
        obj = (1.0, 0.75 + lateral + r, r)        # nearest face `lateral` from the center line
        for k in range(4):
            out = run(det, START, [obj], 0.1 * k)
        assert bool(out.objects) == reported, (lateral, out.objects)


def test_corridor_from_w3_job_path_message():
    """W3's own publisher code builds the nav_msgs/Path that the node reads."""
    pytest.importorskip("nav_msgs.msg")
    import sys
    project = Path(__file__).resolve().parents[2]
    sys.path.insert(0, str(project))
    sys.path.insert(0, str(project / "perception" / "scripts"))
    from navigation.ros_io import RosRobotIO
    from object_detector_node import path_points
    from builtin_interfaces.msg import Time

    sent = []

    class FakeNode:                      # only what publish_path touches
        def get_clock(self):
            class C:
                def now(self):
                    class N:
                        def to_msg(self):
                            return Time(sec=1)
                    return N()
            return C()

    fake = type("IO", (), {})()
    fake.node = FakeNode()
    fake.path_pub = type("P", (), {"publish": lambda self, m: sent.append(m)})()
    RosRobotIO.publish_path(fake, [(0.5, 0.75), (0.6, 0.75), (0.6, 1.45)])   # turn left
    RosRobotIO.publish_path(fake, [])                                     # idle
    msg, idle = sent
    assert msg.header.frame_id == "map"
    path = path_points(msg)
    assert path_points(idle) is None
    det = make_detector()
    for k in range(4):                    # straight ahead, but off this path
        out = run(det, START, [(1.0, 0.75, 0.05)], 0.1 * k, path=path)
    assert out.objects == []
    det = make_detector()
    for k in range(4):                    # on the path after the turn
        out = run(det, START, [(0.6, 1.2, 0.05)], 0.1 * k, path=path)
    assert len(out.objects) == 1 and out.stop


def test_corridor_follows_the_planned_path():
    path = [(0.5, 0.75), (0.6, 0.75), (0.6, 1.45)]        # turns left after 10 cm
    det = make_detector()
    ahead = (1.0, 0.75, 0.05)                             # straight ahead, off the path
    for k in range(4):
        out = run(det, START, [ahead], 0.1 * k, path=path)
    assert out.objects == []
    det = make_detector()
    on_path = (0.6, 1.2, 0.05)
    for k in range(4):
        out = run(det, START, [on_path], 0.1 * k, path=path)
    assert len(out.objects) == 1


def test_moving_cluster_is_a_person_and_clear_needs_three_seconds():
    det = make_detector()
    t, k = 0.0, 0
    # Walks across the path at 0.5 m/s, 0.45 m ahead of the axle.
    y = 0.35
    stops = []
    while y < 1.2:
        out = run(det, START, [(1.05, y, 0.12)], t)
        stops.append(out.stop)
        if out.reason == "person in path":        # seen in the corridor this scan
            last_in_path = t
            person = out.objects[0]
        y += 0.05
        t += 0.1
    assert person["moving"] is True
    # Now gone (out of the corridor, then out of bounds): stop stays on 3 s.
    while t < last_in_path + 2.9:
        out = run(det, START, [(1.05, 2.0, 0.12)], t)
        assert out.stop, f"stop released {t - last_in_path:.1f} s after the person left"
        assert out.objects and out.objects[0]["moving"] is True
        t += 0.1
    t = last_in_path + 3.05
    out = run(det, START, [], t)
    assert not out.stop and out.objects == []


def test_stale_pose_requests_stop():
    det = make_detector()
    r = scan(START, BOXES, [])
    out = det.process_scan(10.0, r, ANGLE_MIN, ANGLE_INC, START, pose_stamp=9.0)
    assert out.stop and out.reason == "no fresh map pose"


def test_stopping_budget_fits_margins():
    margin = Budget(speed_mps=0.15, confirm_scans=1)
    corridor = Budget(speed_mps=0.15, confirm_scans=3)
    assert margin.braking_m() == pytest.approx(0.0225)
    # SF-4: inside the margin, the robot stops before it closes the 20 cm
    # (the lidar sees from 12 cm, i.e. about 1.4 cm beyond the CAD front).
    blind_ahead_of_front = 0.12 - (OFF.footprint.x_max - OFF.lidar.x)
    assert margin.stopping_m() < 0.20 - blind_ahead_of_front
    # SF-1: a box first seen 0.6 m ahead is stopped for well before the margin.
    assert corridor.stopping_m() < 0.60 - 0.20


def test_processing_time_per_scan():
    det = make_detector()
    t0 = time.perf_counter()
    for k in range(50):
        run(det, START, [(1.0, 0.75, 0.05), (0.9, 0.5, 0.1)], 0.1 * k)
    per_scan = (time.perf_counter() - t0) / 50
    print(f"detector + ray caster per scan: {per_scan * 1000:.1f} ms")
    assert per_scan < 0.05


def test_reads_w2_cad_offsets():
    assert OFF.source.endswith("cad_offsets.yaml")
    assert OFF.lidar.x == pytest.approx(0.0731)
    assert OFF.pen_tip.x == pytest.approx(0.1635)
    assert OFF.camera_down.x == pytest.approx(0.0396)
    assert OFF.footprint.x_max == pytest.approx(0.1794)      # pen stage sticks out in front
    assert OFF.footprint.half_width == pytest.approx(0.0774)
    assert OFF.camera["height_above_floor"] == pytest.approx(0.0472)
    assert (OFF.camera["width"], OFF.camera["height"]) == (320, 240)


def test_offsets_yaml_aliases(tmp_path):
    p = tmp_path / "cad_offsets.yaml"
    p.write_text("offsets:\n  laser: {xyz: [0.07, 0.01, 0.09]}\n  pen: {x: -0.09, y: 0.0}\n"
                 "footprint: {length: 0.3, width: 0.2, x_offset: -0.03}\n")
    off = load_offsets(p)
    assert off.lidar.x == pytest.approx(0.07) and off.lidar.y == pytest.approx(0.01)
    assert off.pen_tip.x == pytest.approx(-0.09)
    assert off.camera_down.x == pytest.approx(0.0396)         # fallback kept
    assert off.footprint.x_max == pytest.approx(0.12) and off.footprint.half_width == 0.1


def _turning_box(det, give_rate: bool):
    """Robot turns in place at 0.6 rad/s; the pose used for the scan lags more and more
    (as the unskewed sweep and the pose latency do while the turn speeds up)."""
    obj = (1.15, 0.95, 0.08)
    out = None
    for k in range(12):
        yaw = 0.06 * k
        true = Pose2D(START.x, START.y, yaw)
        est = Pose2D(START.x, START.y, yaw - 0.012 * k)
        out = run(det, true, [obj], 0.1 * k, pose_est=est) if not give_rate else \
            det.process_scan(0.1 * k, scan(true, BOXES + ROOM, [obj], (OFF.lidar.x, OFF.lidar.y), 0.0),
                             ANGLE_MIN, ANGLE_INC, est, 0.1 * k, None, 0.6)
    return [t.moving for t in det.tracks]


def test_static_box_seen_while_turning_is_not_a_person():
    """Live S3 (W7, 2026-11-21): a box was latched as a person during a 0.6 rad/s turn."""
    old = dict(moving_window_scans=3, moving_speed_mps=0.15)         # the window of that run
    assert any(_turning_box(make_detector(**old), give_rate=False))  # the effect, without the rate
    assert not any(_turning_box(make_detector(**old), give_rate=True))
    assert not any(_turning_box(make_detector(), give_rate=True))


def test_static_box_whose_visible_centroid_jitters_is_not_a_person():
    """Live S3 (W8, 2026-11-21): driving past a box shifted its visible-face centroid by a few
    cm between scans (0.15 m/s over 0.2 s), and the box was latched as a person. Over the 1 s
    window a 3 cm jitter is far below 0.08 m/s."""
    det = make_detector()
    for k in range(40):
        jitter = 0.03 if (k // 2) % 2 else 0.0                       # 3 cm jumps every 0.2 s
        run(det, START, [(1.05 + jitter, 0.95, 0.08)], 0.1 * k)
    assert det.tracks and not any(t.moving for t in det.tracks)


def test_person_walking_at_s4_speed_is_a_person():
    """S4's person walks at 0.15 m/s across the path; it must be flagged as moving (SF-3)."""
    det = make_detector()
    y, t, flagged = 0.35, 0.0, False
    while y < 1.3:
        out = run(det, START, [(1.05, y, 0.12)], t)
        flagged |= any(o["moving"] for o in out.objects)
        y += 0.015                                                    # 0.15 m/s at 10 Hz
        t += 0.1
    assert flagged


# ── turning in place (2026-11-28, take edge1b) ──
def _seen(circle, path, pose=START, scans=4):
    det = make_detector()
    for k in range(scans):
        out = run(det, pose, [circle], 0.1 * k, path=path)
    return out


def _turn(pose, to_deg):
    return [(pose.x, pose.y, math.radians(to_deg))]


def _gap(pose, circle):
    """Clearance of the footprint at this pose."""
    from perception_lib.geometry import distance_to_rectangle
    fp = OFF.footprint
    q = pose.to_robot(np.array([circle[:2]]))
    return float(distance_to_rectangle(q, fp.x_min, fp.x_max, fp.y_min, fp.y_max)[0]) - circle[2]


MID = Pose2D(1.0, 0.75, 0.0)            # 0.6 m away is on the sheet in every direction


@pytest.mark.parametrize("heading", [0, 45, 90, 135, 180, 270])
def test_a_turn_does_not_sweep_the_straight_ahead_corridor(heading):
    th = math.radians(heading)
    pose = Pose2D(MID.x, MID.y, th)
    ahead = (pose.x + 0.60 * math.cos(th), pose.y + 0.60 * math.sin(th), 0.04)
    assert not _seen(ahead, _turn(pose, heading + 90), pose).stop
    assert _seen(ahead, None, pose).stop        # idle: straight ahead still counts


@pytest.mark.parametrize("start", [-150, -20, 75.8, 170])
@pytest.mark.parametrize("turn", [-165, -60, -8, 8, 60, 165])
def test_a_turn_stops_exactly_when_the_swept_footprint_would_come_within_20cm(start, turn):
    """Brute force: the true smallest clearance over the turn decides, not a formula of ours."""
    pose = Pose2D(MID.x, MID.y, math.radians(start))
    for bearing in range(0, 360, 15):
        for d in (0.30, 0.36, 0.42, 0.50):
            c = (MID.x + d * math.cos(math.radians(bearing)), MID.y + d * math.sin(math.radians(bearing)), 0.03)
            least = min(_gap(Pose2D(MID.x, MID.y, math.radians(start + turn * k / 60)), c) for k in range(61))
            if abs(least - 0.20) < 0.025:
                continue                        # within scan and shape rounding of the limit
            assert _seen(c, _turn(pose, start + turn), pose).stop == (least < 0.20), (bearing, d, least)


def test_a_half_turn_guards_both_ways_round():
    for side in (90, -90):
        b = math.radians(side)
        c = (MID.x + 0.34 * math.cos(b), MID.y + 0.34 * math.sin(b), 0.03)
        assert _seen(c, _turn(MID, 179), MID).stop and _seen(c, _turn(MID, -179), MID).stop


def test_a_turn_without_a_heading_guards_the_whole_circle():
    for side in range(0, 360, 45):
        b = math.radians(side)
        c = (MID.x + 0.34 * math.cos(b), MID.y + 0.34 * math.sin(b), 0.03)
        assert _seen(c, [(MID.x, MID.y)], MID).stop


def test_the_turn_heading_survives_the_message():
    pytest.importorskip("nav_msgs.msg")
    import sys
    project = Path(__file__).resolve().parents[2]
    sys.path[:0] = [str(project), str(project / "perception" / "scripts")]
    from builtin_interfaces.msg import Time
    from navigation.ros_io import RosRobotIO
    from object_detector_node import path_points
    sent = []
    io = type("IO", (), {})()
    io.node = type("N", (), {"get_clock": lambda s: type("C", (), {"now": lambda s: type(
        "T", (), {"to_msg": lambda s: Time(sec=1)})()})()})()
    io.path_pub = type("P", (), {"publish": lambda s, m: sent.append(m)})()
    for h in (-3.0, -0.5, 0.0, 1.3, 3.1):
        RosRobotIO.publish_path(io, [(0.4, 0.5)], h)
        (x, y, yaw), = path_points(sent[-1])
        assert (x, y) == (0.4, 0.5) and yaw == pytest.approx(h)


def test_the_20cm_margin_holds_whatever_the_path_says():
    beside = (MID.x, MID.y + OFF.footprint.half_width + 0.15 + 0.03, 0.03)
    away = [(MID.x, MID.y), (MID.x + 0.5, MID.y - 0.6)]
    for path in (None, _turn(MID, -5), away):
        assert _seen(beside, path, MID).stop
