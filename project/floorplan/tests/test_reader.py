"""Tests for the DXF reader: FP-1 (DXF version), FP-2 (units), FP-3 (layers), FP-5 (entities).

Claude-written (2026-11-20), workstream W1.
"""
from __future__ import annotations

import math

import pytest
from conftest import Drawing, good_drawing

from floorplan.dxf_reader import read_dxf


def codes(plan, level=None):
    return [i.code for i in plan.issues if level is None or i.level == level]


# ----- FP-2 units -----

@pytest.mark.parametrize("units,scale", [(6, 1.0), (5, 100.0), (4, 1000.0)])
def test_units_scale_to_meters(tmp_path, units, scale):
    plan = read_dxf(str(good_drawing(scale=scale, units=units).save(tmp_path / "u.dxf")))
    assert not plan.errors, plan.errors
    l1 = next(ln for ln in plan.lines if ln.id == "L1")
    assert l1.points[0] == pytest.approx((0.5, 0.6))
    assert l1.points[1] == pytest.approx((1.5, 0.6))
    box = next(sh for sh in plan.shapes if sh.id == "BOX1")
    assert box.height_m == pytest.approx(0.25)  # OBJHEIGHT is in drawing units, scaled too
    assert plan.units == {6: "m", 5: "cm", 4: "mm"}[units]


def test_no_units_is_refused(tmp_path):
    d = good_drawing()
    d.doc.header["$INSUNITS"] = 0
    plan = read_dxf(str(d.save(tmp_path / "n.dxf")))
    assert "no_units" in codes(plan, "error")
    assert "UNITS" in plan.errors[0].message


def test_inches_are_refused(tmp_path):
    d = good_drawing()
    d.doc.header["$INSUNITS"] = 1
    assert "bad_units" in codes(read_dxf(str(d.save(tmp_path / "i.dxf"))), "error")


# ----- FP-1 file format -----

def test_r12_is_refused(tmp_path):
    d = Drawing(version="R12", units=None)
    d.msp.add_line((0, 0), (1, 0), dxfattribs={"layer": "PLANNED_MARKING"})
    plan = read_dxf(str(d.save(tmp_path / "r12.dxf")))
    assert "old_dxf" in codes(plan, "error")


def test_not_a_dxf(tmp_path):
    p = tmp_path / "x.dxf"
    p.write_bytes(b"this is a DWG pretending to be a DXF\x00\x01")
    assert codes(read_dxf(str(p)), "error") in (["not_dxf"], ["unreadable"])


# ----- FP-3 layers and ids -----

def test_linemark_ids_and_numbering(tmp_path):
    d = good_drawing()
    d.line((0.5, 0.3), (1.0, 0.3))            # untagged: L1 and L2 are taken, so it becomes L3
    plan = read_dxf(str(d.save(tmp_path / "t.dxf")))
    ids = [ln.id for ln in plan.lines]
    assert ids == ["L1", "L2", "L3"]
    assert "untagged_line" in codes(plan, "warning")


def test_other_layers_are_ignored(tmp_path):
    d = good_drawing()
    d.doc.layers.add("ANNOTATION")
    d.msp.add_line((0, 0), (5, 5), dxfattribs={"layer": "ANNOTATION"})
    d.msp.add_arc((1, 1), 0.2, 0, 90, dxfattribs={"layer": "DOORS"})
    plan = read_dxf(str(d.save(tmp_path / "o.dxf")))
    assert len(plan.lines) == 2 and not plan.issues


def test_dock_pose_and_heading(tmp_path):
    d = good_drawing()
    plan = read_dxf(str(d.save(tmp_path / "d.dxf")))
    assert (plan.dock.x, plan.dock.y) == pytest.approx((0.25, 0.75))
    assert plan.dock.heading_deg == pytest.approx(0.0)


def test_dock_heading_line_drawn_backwards(tmp_path):
    d = Drawing()
    d.line((0.5, 0.5), (1.5, 0.5), "L1")
    d.msp.add_circle((0.2, 0.2), 0.05, dxfattribs={"layer": "ROBOT_START"})
    d.msp.add_line((0.2, 0.4), (0.2, 0.2), dxfattribs={"layer": "ROBOT_START"})  # tip first
    plan = read_dxf(str(d.save(tmp_path / "h.dxf")))
    assert plan.dock.heading_deg == pytest.approx(90.0)


def test_default_heights(tmp_path):
    d = good_drawing()
    d.line((2.5, 0), (2.5, 1.5), layer="WALLS")
    d.poly([(3, 3), (3.2, 3), (3.2, 3.2), (3, 3.2)], True, "C1", "COLUMNS")
    d.poly([(4, 4), (4.3, 4), (4.3, 4.3)], True, None, "EQUIPMENT")
    plan = read_dxf(str(d.save(tmp_path / "h.dxf")))
    heights = {sh.layer: sh.height_m for sh in plan.shapes if sh.layer != "EQUIPMENT"}
    assert heights == {"WALLS": 0.5, "COLUMNS": 0.5}
    untagged = next(sh for sh in plan.shapes if sh.id.startswith("EQUIPMENT_"))
    assert untagged.height_m == pytest.approx(0.3)


def test_boundary_and_reference_marks(tmp_path):
    d = good_drawing()
    for k, (x, y) in enumerate([(0.05, 0.05), (1.95, 0.05)], start=1):
        d.tag(d.msp.add_point((x, y), dxfattribs={"layer": "REFERENCE_MARKS"}), f"R{k}")
    plan = read_dxf(str(d.save(tmp_path / "b.dxf")))
    assert plan.boundary == [(0, 0), (2.0, 0), (2.0, 1.5), (0, 1.5)]
    assert [(m.id, m.x, m.y) for m in plan.ref_marks] == [("R1", 0.05, 0.05), ("R2", 1.95, 0.05)]


# ----- FP-5 entities -----

def test_polyline_is_one_line_with_segments(tmp_path):
    d = good_drawing()
    d.poly([(0.5, 0.3), (1.0, 0.3), (1.0, 0.45)], tag="P1")
    d.poly([(0.6, 1.0), (0.9, 1.0), (0.9, 1.1)], closed=True, tag="P2")
    plan = read_dxf(str(d.save(tmp_path / "p.dxf")))
    p1 = next(ln for ln in plan.lines if ln.id == "P1")
    p2 = next(ln for ln in plan.lines if ln.id == "P2")
    assert len(p1.points) == 3
    assert p2.points[0] == p2.points[-1] and len(p2.points) == 4   # closed: first point repeated


def test_old_style_polyline(tmp_path):
    d = good_drawing()
    pl = d.msp.add_polyline2d([(0.5, 0.3), (1.0, 0.3), (1.2, 0.4)], dxfattribs={"layer": "PLANNED_MARKING"})
    d.tag(pl, "P9")
    plan = read_dxf(str(d.save(tmp_path / "pl.dxf")))
    p9 = next(ln for ln in plan.lines if ln.id == "P9")
    assert len(p9.points) == 3


def test_arcs_on_marking_layer_are_reported(tmp_path):
    d = good_drawing()
    d.msp.add_arc((1, 1), 0.2, 0, 90, dxfattribs={"layer": "PLANNED_MARKING"})
    d.msp.add_circle((1, 1), 0.2, dxfattribs={"layer": "PLANNED_MARKING"})
    bulged = d.msp.add_lwpolyline([(0.5, 0.3, 0, 0, 0.5), (1.0, 0.3, 0, 0, 0)], format="xyseb",
                                  dxfattribs={"layer": "PLANNED_MARKING"})
    d.tag(bulged, "B1")
    plan = read_dxf(str(d.save(tmp_path / "a.dxf")))
    msgs = " ".join(w.message for w in plan.warnings)
    assert "ARC" in msgs and "CIRCLE" in msgs and "not supported" in msgs
    assert "arc_segment" in codes(plan, "warning")
    assert [ln.id for ln in plan.lines] == ["L1", "L2"]      # the unsupported ones were skipped


def test_rounded_obstacle_is_flattened(tmp_path):
    d = good_drawing()
    d.msp.add_lwpolyline([(3, 3, 0, 0, 1.0), (3.4, 3, 0, 0, 0), (3.4, 2.6, 0, 0, 0)], format="xyseb",
                         close=True, dxfattribs={"layer": "EQUIPMENT"})
    plan = read_dxf(str(d.save(tmp_path / "r.dxf")))
    sh = plan.shapes[-1]
    assert sh.kind == "polygon" and len(sh.points) > 5


def test_block_insert_is_expanded(tmp_path):
    d = good_drawing()
    blk = d.doc.blocks.new("CRATE")
    blk.add_lwpolyline([(0, 0), (0.3, 0), (0.3, 0.3), (0, 0.3)], close=True)   # layer 0
    d.msp.add_blockref("CRATE", (3, 3), dxfattribs={"layer": "EQUIPMENT"})
    plan = read_dxf(str(d.save(tmp_path / "blk.dxf")))
    crate = plan.shapes[-1]
    assert crate.layer == "EQUIPMENT" and crate.kind == "polygon"
    assert min(p[0] for p in crate.points) == pytest.approx(3.0)


def test_circle_obstacle(tmp_path):
    d = good_drawing()
    d.msp.add_circle((3, 3), 0.2, dxfattribs={"layer": "COLUMNS"})
    plan = read_dxf(str(d.save(tmp_path / "c.dxf")))
    col = plan.shapes[-1]
    assert col.kind == "circle" and col.radius == pytest.approx(0.2)
    assert all(math.dist(p, (3, 3)) == pytest.approx(0.2) for p in col.points)
