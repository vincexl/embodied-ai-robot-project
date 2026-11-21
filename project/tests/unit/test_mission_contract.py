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


def test_lidar_silence_abort_is_a_localization_gap():
    """W5's Aborted records for a lidar silence map to LC-4's localization_gap (W7)."""
    from scoring.joblog import expand
    a = expand({"ts": "2026-11-21T13:30:54+00:00", "kind": "state", "line_id": "L1", "outcome": "Aborted",
                "note": "safety stop: /safety/stop is true (no lidar scans)", "abort_code": "safety_stop"})
    b = expand({"ts": "2026-11-21T13:30:54+00:00", "kind": "state", "line_id": "L1", "outcome": "Aborted",
                "note": "localization silent for 1.05 s", "abort_code": "localization_silent"})
    c = expand({"ts": "2026-11-21T13:30:54+00:00", "kind": "state", "line_id": "L1", "outcome": "Aborted",
                "note": "safety stop: /safety/stop is true (unexpected object in path)", "abort_code": "safety_stop"})
    assert [e["event"] for e in a] == ["line_state", "localization_gap"]
    assert [e["event"] for e in b] == ["line_state", "localization_gap"]
    assert [e["event"] for e in c] == ["line_state"]
    r = expand({"ts": "2026-11-21T13:31:00+00:00", "kind": "update_rejected", "line_id": "L2", "dx": 0.5})
    assert r[0]["event"] == "update_rejected"
