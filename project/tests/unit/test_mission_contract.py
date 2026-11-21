"""mission.json contract check (section 6.3) against W1's wall segments.

Claude-written, 2026-11-21 (W7 integration).
"""
from scoring.mission import validate_mission


def _mission(obstacles):
    return {"plan": "t", "sha256": "x", "units": "m", "bounds": [[0, 0], [2, 1]],
            "dock": {"x": 0.1, "y": 0.1, "heading_deg": 0.0},
            "lines": [{"id": "L1", "points": [[0.5, 0.5], [1.0, 0.5]], "length_m": 0.5}],
            "obstacles": obstacles, "landmarks": [], "warnings": []}


def test_two_point_wall_segment_is_allowed():
    assert validate_mission(_mission([{"id": "W1_s1", "layer": "WALLS", "polygon": [[0, 0], [2, 0]]}])) == []


def test_two_point_equipment_is_still_refused():
    probs = validate_mission(_mission([{"id": "B1", "layer": "EQUIPMENT", "polygon": [[0, 0], [1, 0]]}]))
    assert probs and "three corners" in probs[0]
