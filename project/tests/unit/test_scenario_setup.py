"""Scenario set-up helpers of S3 and S4 (W8, 2026-11-21). Claude-written.

S3: the box goes on L2 but outside the SF-4 margin of the robot parked after job 1;
the reported visible-face point is compared with the box's nearest face.
S4: the person crosses the line being drawn ahead of the robot, inside what is left.
"""
import math

import numpy as np

from scenarios.s3_box_between_jobs import clearance_from, face_distance, pick_box
from scenarios.s4_person_crossing import crossing_point

# The live paper-test plan (W1's maps/paper_test/mission.json on 2026-11-21).
MISSION = {"lines": [{"id": "L1", "points": [[0.72, 0.45], [1.3, 0.45]]},
                     {"id": "L2", "points": [[0.72, 0.8], [1.3, 0.8]]}]}
PARKED = (1.1365, 0.45)            # axle after "mark L1": pen tip at L1's end


def test_box_is_on_l2_and_clear_of_the_parked_robot():
    for i in range(3):
        bx, by = pick_box(MISSION, PARKED, i)
        assert by == 0.8 and 0.72 <= bx <= 1.3
        assert clearance_from(PARKED, (bx, by)) >= 0.25


def test_old_middle_points_were_inside_the_margin():
    """Why live S3 failed: a box in the middle of L2 is 0.17-0.19 m from the parked robot."""
    assert clearance_from(PARKED, (0.9214, 0.8)) < 0.20


def test_face_distance():
    box = (1.0, 0.8)
    assert math.isclose(face_distance((0.9, 0.8), box), 0.0, abs_tol=1e-12)      # on the west face
    assert math.isclose(face_distance((1.0, 0.8), box), 0.1)                     # the centre
    assert math.isclose(face_distance((0.85, 0.8), box), 0.05)                   # 5 cm outside
    # live S3 run 1: reported (0.970, 0.736) for a box at (0.9214, 0.8): 3.6 cm from the face
    assert math.isclose(face_distance((0.97, 0.736), (0.9214, 0.8)), 0.036, abs_tol=1e-6)


def test_crossing_is_ahead_in_the_direction_of_travel_and_on_the_line():
    p0, u = np.array([0.72, 0.45]), np.array([1.0, 0.0])
    c = crossing_point(p0, u, 0.58, 0.6, 0.45, 0.0, ahead=0.5)
    assert np.allclose(c, [1.1, 0.45])
    c = crossing_point(p0, u, 0.58, 1.3, 0.45, math.pi, ahead=0.4)       # drawn in reverse
    assert np.allclose(c, [0.9, 0.45])
    c = crossing_point(p0, u, 0.58, 1.0, 0.45, 0.0, ahead=0.62)          # kept on the line
    assert np.allclose(c, [1.28, 0.45])
