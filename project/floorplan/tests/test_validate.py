"""Tests for every FP-4 check (errors and warnings), plus the RW-2 landmark visibility check.

Claude-written (2026-11-20), workstream W1.
"""
from __future__ import annotations

import pytest
from conftest import Drawing, good_drawing

from floorplan.convert import check_report, convert
from floorplan.validate import face_check, landmark_segments


def issues(d: Drawing, tmp_path, name="v.dxf"):
    plan, _ = check_report(d.save(tmp_path / name))
    return plan


def codes(plan, level):
    return [i.code for i in plan.issues if i.level == level]


def test_good_plan_has_no_issues(tmp_path):
    plan = issues(good_drawing(), tmp_path)
    assert plan.issues == [], [i.message for i in plan.issues]


def test_missing_marking_layer(tmp_path):
    d = Drawing(layers=("WALLS", "EQUIPMENT", "COLUMNS", "ROBOT_START"))
    d.box(0, 0, 0.3, 0.3)
    d.dock(1, 1)
    plan = issues(d, tmp_path)
    assert "no_marking_layer" in codes(plan, "error")


def test_no_lines(tmp_path):
    d = Drawing()
    d.boundary(0, 0, 2, 2)
    d.box(0.1, 0.1, 0.4, 0.4)
    d.dock(1, 1)
    plan = issues(d, tmp_path)
    assert "no_lines" in codes(plan, "error")


def test_missing_optional_layers_warn(tmp_path):
    d = Drawing(layers=("PLANNED_MARKING", "ROBOT_START"))
    d.line((0.5, 0.5), (1.5, 0.5), "L1")
    d.dock(0.2, 0.2)
    plan = issues(d, tmp_path)
    w = codes(plan, "warning")
    assert w.count("missing_layer") == 3          # WALLS, EQUIPMENT, COLUMNS
    assert "no_landmarks" in w and "no_area" in w
    assert not plan.errors


def test_duplicate_ids(tmp_path):
    d = good_drawing()
    d.line((0.5, 0.4), (1.2, 0.4), "L1")
    plan = issues(d, tmp_path)
    assert "duplicate_id" in codes(plan, "error")
    assert "L1 is used 2 times" in plan.errors[0].message


def test_short_line(tmp_path):
    d = good_drawing()
    d.line((1.0, 0.45), (1.04, 0.45), "S1")        # 4 cm
    plan = issues(d, tmp_path)
    assert "short_line" in codes(plan, "error")
    assert "4.0 cm" in next(i.message for i in plan.errors if i.code == "short_line")


def test_line_crossing_obstacle(tmp_path):
    d = good_drawing()
    d.box(0.9, 0.3, 1.1, 0.5, "CRATE")
    d.line((0.6, 0.4), (1.4, 0.4), "X1")           # runs through CRATE
    plan = issues(d, tmp_path)
    assert any(i.code == "crosses_obstacle" and "X1" in i.message and "CRATE" in i.message for i in plan.errors)


def test_line_inside_obstacle(tmp_path):
    d = good_drawing()
    d.box(0.6, 0.25, 1.4, 0.5, "BIG")
    d.line((0.7, 0.4), (1.3, 0.4), "IN")           # entirely inside, touches no edge
    plan = issues(d, tmp_path)
    assert any(i.code == "crosses_obstacle" and "IN" in i.message for i in plan.errors)


def test_line_crossing_a_wall(tmp_path):
    d = good_drawing()
    d.line((1.0, 0.3), (1.0, 0.5), layer="WALLS")
    d.line((0.6, 0.4), (1.4, 0.4), "W1")
    plan = issues(d, tmp_path)
    assert any(i.code == "crosses_obstacle" and "W1" in i.message for i in plan.errors)


def test_line_too_close_to_wall_is_error(tmp_path):
    d = good_drawing()
    d.line((0.4, 0.35), (1.6, 0.35), layer="WALLS")
    d.line((0.6, 0.41), (1.4, 0.41), "N1")         # 6 cm from the wall: robot cannot reach
    plan = issues(d, tmp_path)
    msg = next(i.message for i in plan.errors if i.code == "too_close")
    assert "N1" in msg and "6.0 cm" in msg and "cannot reach" in msg


def test_line_close_to_box_is_warning(tmp_path):
    d = good_drawing()
    d.line((0.46, 0.30), (0.9, 0.30), "C1")        # 12 cm from BOX1's right side
    plan = issues(d, tmp_path)
    assert "close" in codes(plan, "warning")
    assert not plan.errors


def test_line_outside_area(tmp_path):
    d = good_drawing()
    d.line((1.5, 0.75), (2.4, 0.75), "O1")
    plan = issues(d, tmp_path)
    assert "outside_area" in codes(plan, "error")


def test_line_too_close_to_edge(tmp_path):
    d = good_drawing()
    d.line((0.6, 1.45), (1.4, 1.45), "E1")         # 5 cm from the paper edge
    plan = issues(d, tmp_path)
    assert "too_close_edge" in codes(plan, "error")


def test_line_close_to_edge_warns(tmp_path):
    d = good_drawing()
    d.line((0.6, 1.38), (1.4, 1.38), "E2")         # 12 cm from the edge
    plan = issues(d, tmp_path)
    assert "close_edge" in codes(plan, "warning") and not plan.errors


def test_no_dock(tmp_path):
    d = Drawing()
    d.boundary(0, 0, 2, 1.5)
    d.box(0.1, 0.1, 0.3, 0.3)
    d.line((0.5, 0.6), (1.5, 0.6), "L1")
    plan = issues(d, tmp_path)
    assert "no_dock" in codes(plan, "error")


def test_dock_layer_missing(tmp_path):
    d = Drawing(layers=("PLANNED_MARKING", "EQUIPMENT", "WALLS", "COLUMNS"))
    d.line((0.5, 0.6), (1.5, 0.6), "L1")
    plan = issues(d, tmp_path)
    assert "no_dock" in codes(plan, "error")


def test_dock_inside_obstacle_and_outside_area(tmp_path):
    d = good_drawing()
    d.dock(0.2, 0.2)                               # second dock is ignored with a warning
    plan = issues(d, tmp_path)
    assert "many_docks" in codes(plan, "warning")
    d2 = Drawing()
    d2.boundary(0, 0, 2, 1.5)
    d2.box(0.1, 0.1, 0.4, 0.4, "B")
    d2.line((0.5, 0.6), (1.5, 0.6), "L1")
    d2.dock(0.2, 0.2)
    assert "dock_in_obstacle" in codes(issues(d2, tmp_path, "d2.dxf"), "error")
    d3 = Drawing()
    d3.boundary(0, 0, 2, 1.5)
    d3.box(0.1, 0.1, 0.4, 0.4, "B")
    d3.line((0.5, 0.6), (1.5, 0.6), "L1")
    d3.dock(2.5, 0.2)
    assert "dock_outside" in codes(issues(d3, tmp_path, "d3.dxf"), "error")


def test_low_obstacle_warns(tmp_path):
    d = good_drawing()
    d.box(0.9, 1.2, 1.1, 1.35, "FLAT", height=0.10)
    plan = issues(d, tmp_path)
    assert any(i.code == "low_obstacle" and "FLAT" in i.message for i in plan.warnings)


def test_weak_landmarks_warns(tmp_path):
    d = Drawing()
    d.boundary(0, 0, 2, 1.5)
    d.line((0.3, 0.75), (1.0, 0.75), "L1")
    d.line((1.8, 0.2), (1.8, 0.4), layer="WALLS")  # one face only: position not fixed
    d.dock(0.2, 0.3)
    plan = issues(d, tmp_path)
    assert "weak_landmarks" in codes(plan, "warning")


def test_face_check_counts_box_faces():
    """From outside a box's corner the lidar sees two faces at right angles."""
    from floorplan.dxf_reader import ParsedPlan, Shape
    plan = ParsedPlan(path="")
    plan.shapes.append(Shape("B", "EQUIPMENT", "polygon", [(1, 1), (1.3, 1), (1.3, 1.3), (1, 1.3)], 0.3, "1"))
    a, b = landmark_segments(plan)
    n, spread = face_check((0.5, 0.5), a, b)
    assert n == 2 and spread == pytest.approx(90.0)


def test_errors_stop_conversion(tmp_path):
    d = good_drawing()
    d.line((1.0, 0.45), (1.03, 0.45), "S1")
    out = tmp_path / "job"
    res = convert(d.save(tmp_path / "bad.dxf"), out)
    assert not res.ok and res.errors and not out.exists()


def test_warnings_do_not_stop_conversion(tmp_path):
    d = good_drawing()
    d.line((0.46, 0.30), (0.9, 0.30), "C1")
    res = convert(d.save(tmp_path / "w.dxf"), tmp_path / "job")
    assert res.ok and res.warnings
