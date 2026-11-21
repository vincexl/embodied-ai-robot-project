"""Unit tests for the pen trace bookkeeping (SM-5, SM-8) and world preparation.

Claude-written, 2026-11-20.
"""

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from pen_trace_logic import PenTracer, pen_tip_world, yaw_from_quaternion  # noqa: E402

FIXTURES = os.path.join(os.path.dirname(__file__), "fixtures")


def test_pen_tip_world_offsets_rotate_with_heading():
    assert pen_tip_world(1.0, 2.0, 0.0, 0.16, 0.0) == pytest.approx((1.16, 2.0))
    assert pen_tip_world(1.0, 2.0, math.pi / 2, 0.16, 0.0) == pytest.approx((1.0, 2.16))
    assert pen_tip_world(0.0, 0.0, math.pi, 0.1, 0.02) == pytest.approx((-0.1, -0.02))


def test_yaw_from_quaternion():
    yaw = 0.7
    assert yaw_from_quaternion(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


def test_straight_stroke_polyline_and_ink():
    t = PenTracer(min_step=0.001, spawn_every=0.02)
    pts, segs = [], []
    t.update((0.0, 0.0), False)
    for i in range(101):                      # 0..0.5 m in 5 mm steps
        p, s = t.update((i * 0.005, 0.0), True)
        pts += p
        segs += s
    p, s = t.update((0.5, 0.0), False)        # pen lifts
    segs += s
    assert t.stroke == 1 and len(t.strokes) == 1
    assert len(pts) == 101 and pts[0] == (1, 0.0, 0.0)
    # ink covers the stroke end to end, in 2 cm pieces
    assert segs[0][0] == (0.0, 0.0)
    assert segs[-1][1] == pytest.approx((0.5, 0.0))
    assert sum(math.dist(a, b) for a, b in segs) == pytest.approx(0.5)
    assert 20 <= len(segs) <= 26          # 2-2.5 cm each with 5 mm steps


def test_no_ink_while_up_and_new_stroke_numbers():
    t = PenTracer()
    for x in (0.0, 0.1, 0.2):
        p, s = t.update((x, 0.0), False)
        assert p == [] and s == []
    t.update((0.2, 0.0), True)
    t.update((0.3, 0.0), True)
    t.update((0.3, 0.0), False)
    t.update((0.5, 0.0), True)
    assert t.stroke == 2
    assert len(t.all_strokes()) == 2


def test_dot_when_pen_taps_without_moving():
    t = PenTracer()
    t.update((1.0, 1.0), True)
    _, segs = t.update((1.0, 1.0), False)
    assert segs == [((1.0, 1.0), (1.0, 1.0))]


def test_prepare_world_adds_missing_plugins(tmp_path):
    from gz_util import prepare_world
    src = tmp_path / "w.sdf"
    src.write_text("<?xml version='1.0'?><sdf version='1.8'><world name='plan'>"
                   "<plugin filename='ignition-gazebo-physics-system' name='ignition::gazebo::systems::Physics'/>"
                   "</world></sdf>")
    dst = tmp_path / "out" / "world.sdf"
    assert prepare_world(str(src), str(dst)) == "plan"
    text = dst.read_text()
    assert text.count("physics-system") == 1
    for name in ("user-commands", "scene-broadcaster", "sensors-system", "imu-system"):
        assert name in text


def test_stub_fixture_world_and_mission():
    import json
    from gz_util import load_dock, world_name
    world = os.path.join(FIXTURES, "stub_job", "world.sdf")
    mission = os.path.join(FIXTURES, "stub_job", "mission.json")
    assert world_name(world) == "stub_job"
    x, y, yaw = load_dock(mission)
    assert (x, y) == (0.3, 0.3) and yaw == 0.0
    with open(mission) as f:
        m = json.load(f)
    assert len(m["obstacles"]) == 4 and all(o["height_m"] == 0.3 for o in m["obstacles"])


def test_walk_position_follows_the_actor_script():
    from gz_util import walk_position, walk_waypoints
    wps = walk_waypoints(0.0, 0.0, 0.8, 0.0, 0.4)          # 2 s out, 0.8 s turn, 2 s back, 0.8 s turn
    assert wps[-1][0] == pytest.approx(5.6)
    assert walk_position(0.0, 0.0, 0.0, 0.8, 0.0) == pytest.approx((0.0, 0.0))
    assert walk_position(1.0, 0.0, 0.0, 0.8, 0.0) == pytest.approx((0.4, 0.0))
    assert walk_position(2.4, 0.0, 0.0, 0.8, 0.0) == pytest.approx((0.8, 0.0))   # turning at the end
    assert walk_position(3.8, 0.0, 0.0, 0.8, 0.0) == pytest.approx((0.4, 0.0))   # half way back
    assert walk_position(5.6 + 1.0, 0.0, 0.0, 0.8, 0.0) == pytest.approx((0.4, 0.0))  # loops
