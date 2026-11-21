"""The walking person's speed is a ROS parameter of sim_objects (person_speed_mps), used for
both the Gazebo actor script and the logged true track (S4, SM-7).

Claude-written, 2026-11-21 (W8).
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

from gz_util import (PERSON_SPEED_DEFAULT, valid_speed, walk_position,  # noqa: E402
                     walk_waypoints, walking_person_sdf)


def test_default_speed_is_s4s_slow_crossing():
    assert PERSON_SPEED_DEFAULT == 0.15


@pytest.mark.parametrize("given, expected", [(0.15, 0.15), (0.4, 0.4), (0.0, 0.15), (-1.0, 0.15),
                                             (math.nan, 0.15), (0.01, 0.05), (9.0, 2.0)])
def test_valid_speed(given, expected):
    assert valid_speed(given) == pytest.approx(expected)


def test_walk_takes_distance_over_speed():
    wps = walk_waypoints(0.0, 0.0, 1.2, 0.0, 0.15)
    assert wps[1][0] == pytest.approx(8.0)
    assert walk_position(4.0, 0.0, 0.0, 1.2, 0.0, 0.15) == pytest.approx((0.6, 0.0))


def test_actor_script_uses_the_given_speed():
    sdf = walking_person_sdf("p1", 0.0, 0.0, 1.2, 0.0, 0.15)
    assert "<time>8.00</time>" in sdf and "<delay_start>0.000</delay_start>" in sdf


def test_actor_script_starts_at_the_insert_time():
    """Gazebo runs the script on world sim time; delay_start puts its start at the insert."""
    sdf = walking_person_sdf("p1", 0.0, 0.0, 1.2, 0.0, 0.15, start_s=30.782)
    assert "<delay_start>30.782</delay_start>" in sdf


def test_walk_once_then_stand():
    """Default person: one crossing, then it stands at walk_to (a removed actor kept walking
    in the lidar's view, live S4)."""
    assert walk_position(4.0, 0.0, 0.0, 1.2, 0.0, 0.15, loop=False) == pytest.approx((0.6, 0.0))
    assert walk_position(30.0, 0.0, 0.0, 1.2, 0.0, 0.15, loop=False) == pytest.approx((1.2, 0.0))
    sdf = walking_person_sdf("p1", 0.0, 0.0, 1.2, 0.0, 0.15, start_s=5.0, loop=False)
    assert sdf.count("<waypoint>") == 3 and "<time>3608.00</time>" in sdf
