"""Tests for the job folder: map origin (FP-6a, FP-7), world.sdf (FP-6b), mission.json (FP-6c,
section 6.3), preview (FP-6d), checksum (FP-9), the CLI, and the committed paper-test and
factory plans (RW-1, RW-2, D3).

Claude-written (2026-11-20), workstream W1.
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from conftest import REPO, Drawing, good_drawing
from PIL import Image

from floorplan.convert import convert, main, sha256_file
from floorplan.geometry import point_segment_distance, segments_of
from floorplan.mission import REQUIRED_KEYS, MissionError, load_mission
from floorplan.raster import FREE, OCCUPIED, UNKNOWN, Grid
from floorplan.validate import face_check, landmark_segments, plan_bounds

PAPER = REPO / "maps" / "paper_test"


@pytest.fixture
def job(tmp_path):
    d = good_drawing()
    d.line((2.5, -0.5), (2.5, 2.0), layer="WALLS")          # an open wall outside the paper
    d.poly([(3, 0), (3, 1), (3.5, 1)], layer="WALLS")        # an open 2-segment wall
    src = d.save(tmp_path / "plan.dxf")
    out = tmp_path / "plan_v1"
    res = convert(src, out)
    assert res.ok, res.errors
    return src, out


def read_map(out):
    meta = yaml.safe_load((out / "map.yaml").read_text())
    img = np.array(Image.open(out / meta["image"]))
    return meta, img


def cell_value(meta, img, x, y):
    """Look a drawing point up in the grid the way map_server/RViz do it."""
    res = meta["resolution"]
    ox, oy, _ = meta["origin"]
    col = int(math.floor((x - ox) / res))
    row = img.shape[0] - 1 - int(math.floor((y - oy) / res))
    return img[row, col]


# ----- FP-6(a), FP-7: occupancy grid -----

def test_map_yaml(job):
    meta, img = read_map(job[1])
    assert meta["resolution"] == 0.01 and meta["mode"] == "trinary"
    ox, oy, yaw = meta["origin"]
    assert yaw == 0.0
    assert round(ox / 0.01, 6) == int(round(ox / 0.01))     # origin on a whole cell: no shift
    assert img.dtype == np.uint8


def test_known_points_land_in_the_right_cells(job):
    meta, img = read_map(job[1])
    assert cell_value(meta, img, 0.20, 0.20) == OCCUPIED     # inside BOX1 (0.10-0.34, 0.10-0.28)
    assert cell_value(meta, img, 0.335, 0.275) == OCCUPIED   # last cell inside BOX1's corner
    assert cell_value(meta, img, 0.355, 0.20) == FREE        # 1.5 cm right of BOX1
    assert cell_value(meta, img, 0.20, 0.295) == FREE        # 1.5 cm above BOX1
    assert cell_value(meta, img, 1.00, 0.75) == FREE         # open paper
    assert cell_value(meta, img, -0.1, 0.75) == UNKNOWN      # outside the paper (margin)
    assert cell_value(meta, img, 1.78, 1.31) == OCCUPIED     # BOX3


def test_grid_cell_math():
    g = Grid([(0, 0), (2, 0), (2, 1.5), (0, 1.5)])
    assert (g.ox, g.oy) == (-0.25, -0.25)
    assert g.cell(-0.25, -0.25) == (g.h - 1, 0)              # origin = lower-left corner of the last row
    assert g.cell(0.0, 0.0) == (g.h - 1 - 25, 25)
    assert g.cell(0.009, 0.0) == g.cell(0.0, 0.0)
    assert g.cell(0.010, 0.0)[1] == 26


def test_map_origin_snaps_for_odd_extents(tmp_path):
    g = Grid([(0.123, -0.456), (1.0, -0.456), (1.0, 0.3)])
    assert abs(g.ox / 0.01 - round(g.ox / 0.01)) < 1e-9 and g.ox <= 0.123 - 0.25


# ----- FP-6(c), section 6.3: mission.json -----

def test_mission_schema(job):
    src, out = job
    raw = json.loads((out / "mission.json").read_text())
    assert list(raw.keys()) == list(REQUIRED_KEYS)
    assert raw["plan"] == "plan_v1" and raw["units"] == "m"
    assert raw["sha256"] == sha256_file(src) == sha256_file(out / "plan.dxf")
    assert raw["bounds"] == [[0.0, 0.0], [2.0, 1.5]]
    assert raw["dock"] == {"x": 0.25, "y": 0.75, "heading_deg": 0.0}
    l1 = raw["lines"][0]
    assert l1 == {"id": "L1", "points": [[0.5, 0.6], [1.5, 0.6]], "length_m": 1.0}
    for o in raw["obstacles"]:
        assert set(o) == {"id", "layer", "polygon", "height_m"}
    ids = [o["id"] for o in raw["obstacles"]]
    assert len(ids) == len(set(ids))
    assert "WALLS_2_s1" in ids and "WALLS_2_s2" in ids       # open wall split into 2-point segments
    assert all(len(o["polygon"]) == 2 for o in raw["obstacles"] if o["layer"] == "WALLS")
    assert raw["landmarks"] == [] and raw["warnings"] == []


def test_mission_loader(job):
    m = load_mission(job[1] / "mission.json")
    assert m.line("L2").length_m == pytest.approx(math.dist((0.5, 0.9), (1.4, 1.1)), abs=1e-4)
    assert m.in_bounds(1.0, 0.75) and not m.in_bounds(2.1, 0.75)
    assert not m.in_bounds(0.05, 0.75, margin=0.1)
    box = next(o for o in m.obstacles if o.id == "BOX1")
    assert len(box.edges()) == 4 and box.height_m == 0.25
    wall = next(o for o in m.obstacles if o.layer == "WALLS")
    assert wall.is_segment and len(wall.edges()) == 1
    with pytest.raises(KeyError):
        m.line("L99")


def test_mission_loader_rejects_bad_files(tmp_path, job):
    raw = json.loads((job[1] / "mission.json").read_text())
    for broken in ({k: v for k, v in raw.items() if k != "dock"}, {**raw, "units": "mm"},
                   {**raw, "lines": [{"id": "L1", "points": [[0, 0]], "length_m": 0}]},
                   {**raw, "lines": raw["lines"] + raw["lines"][:1]}):
        p = tmp_path / "m.json"
        p.write_text(json.dumps(broken))
        with pytest.raises(MissionError):
            load_mission(p)


def test_closed_polyline_and_columns_in_mission(tmp_path):
    d = good_drawing()
    d.poly([(0.6, 1.0), (0.9, 1.0), (0.9, 1.1)], closed=True, tag="P2")
    d.poly([(1.0, 0.3), (1.1, 0.3), (1.1, 0.4), (1.0, 0.4)], closed=True, tag="C1", layer="COLUMNS")
    res = convert(d.save(tmp_path / "c.dxf"), tmp_path / "c")
    assert res.ok, res.errors
    m = load_mission(tmp_path / "c" / "mission.json")
    p2 = m.line("P2")
    assert p2.start == p2.end and len(p2.points) == 4
    assert [lm.id for lm in m.landmarks] == ["C1"]
    assert any(o.id == "C1" and o.layer == "COLUMNS" for o in m.obstacles)


def test_units_in_millimeters_give_meters(tmp_path):
    res = convert(good_drawing(scale=1000, units=4).save(tmp_path / "mm.dxf"), tmp_path / "mm")
    m = load_mission(tmp_path / "mm" / "mission.json")
    assert m.line("L1").points == ((0.5, 0.6), (1.5, 0.6)) and m.bounds == ((0, 0), (2, 1.5))


# ----- FP-6(b): world.sdf -----

def test_world_sdf_structure(job):
    root = ET.parse(job[1] / "world.sdf").getroot()
    assert root.tag == "sdf" and root.get("version") == "1.8"
    world = root.find("world")
    models = {m.get("name"): m for m in world.findall("model")}
    assert {"ground_plane", "drawing_area", "BOX1", "BOX2", "BOX3", "BOX4"} <= set(models)
    box = models["BOX1"]
    assert box.findtext("static") == "true"
    pose = [float(v) for v in box.find("link/collision/pose").text.split()]
    size = [float(v) for v in box.find("link/collision/geometry/box/size").text.split()]
    assert pose[:3] == pytest.approx([0.22, 0.19, 0.125])
    assert size == pytest.approx([0.24, 0.18, 0.25])
    assert models["drawing_area"].find("link/collision") is None     # paper is not an obstacle
    wall = models["WALLS_2"]
    assert len(wall.findall("link/collision")) == 2                  # one thin box per segment
    plugins = [p.get("name") for p in world.findall("plugin")]
    assert "ignition::gazebo::systems::Physics" in plugins and "ignition::gazebo::systems::Sensors" in plugins


def test_rotated_box_in_world(tmp_path):
    d = good_drawing()
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    pts = [(1.0 + c * x - s * y, 0.3 + s * x + c * y) for x, y in
           [(-0.1, -0.05), (0.1, -0.05), (0.1, 0.05), (-0.1, 0.05)]]
    d.poly(pts, True, "ROT", "EQUIPMENT")
    res = convert(d.save(tmp_path / "r.dxf"), tmp_path / "r")
    assert res.ok, res.errors
    world = ET.parse(tmp_path / "r" / "world.sdf").getroot().find("world")
    rot = next(m for m in world.findall("model") if m.get("name") == "ROT")
    pose = [float(v) for v in rot.find("link/collision/pose").text.split()]
    assert pose[0:2] == pytest.approx([1.0, 0.3], abs=1e-4)
    assert pose[5] == pytest.approx(math.radians(30), abs=1e-4)
    assert pose[2] == pytest.approx(0.15)                            # default 0.3 m, centered


# ----- FP-6(d), FP-9: preview, files, checksum -----

def test_job_folder_files(job):
    src, out = job
    report = json.loads((out / "report.json").read_text())
    for f in report["files"]:
        assert (out / f).is_file(), f
    assert {"mission.json", "map.pgm", "map.yaml", "world.sdf", "preview.png", "plan.dxf"} <= set(report["files"])
    assert report["sha256"] == sha256_file(src)
    with Image.open(out / "preview.png") as im:
        assert im.size[0] > 500


def test_cli(tmp_path, capsys):
    src = good_drawing().save(tmp_path / "cli.dxf")
    assert main([str(src), "--out", str(tmp_path / "cli_job")]) == 0
    assert "ok: cli_job" in capsys.readouterr().out
    bad = Drawing()
    bad.line((0, 0), (0.01, 0), "L1")
    assert main([str(bad.save(tmp_path / "bad.dxf")), "--out", str(tmp_path / "bad_job")]) == 1
    out = capsys.readouterr().out
    assert "ERROR" in out and "not converted" in out
    assert main([str(tmp_path / "missing.dxf"), "--out", str(tmp_path / "x")]) == 2
    assert main([str(src), "--out", str(tmp_path / "chk"), "--check"]) == 0
    assert not (tmp_path / "chk").exists()


# ----- RW-1, RW-2, D3: the committed paper-test plan -----

def test_paper_test_is_current():
    m = load_mission(PAPER / "mission.json")
    assert m.sha256 == sha256_file(PAPER / "paper_test.dxf"), "re-run the converter on paper_test.dxf"
    assert m.bounds == ((0.0, 0.0), (2.0, 0.88))   # D3 (2026-11-23): 36 in paper roll, < 914 mm wide


def test_paper_test_meets_d3():
    m = load_mission(PAPER / "mission.json")
    assert len(m.lines) == 4
    # On the 0.88 m wide sheet a line along y has room for 0.31 m: 0.15 m to the far edge, the
    # run-up 0.31 m behind its start, and the axle 10 cm inside the near edge there. (Until
    # 2026-11-29 the limit was 0.35 m and L4 was 0.38 m: its run-up started 2.7 cm from the
    # edge, and on the real car the turn there slipped off the sheet.)
    assert all(0.30 <= ln.length_m <= 1.2 for ln in m.lines)
    angles = {round(math.degrees(math.atan2(ln.end[1] - ln.start[1], ln.end[0] - ln.start[0])) % 180, 1)
              for ln in m.lines}
    assert len(angles) >= 3                                  # at least one line not parallel to the others
    boxes = [o for o in m.obstacles if o.layer == "EQUIPMENT"]
    assert len(boxes) == 4 and all(o.height_m >= 0.15 for o in boxes)   # SF-6/RW-2: 15 cm (175 mm boxes, 2026-11-21)
    assert all(m.in_bounds(x, y) for o in boxes for x, y in o.polygon)
    # every line at least 0.15 m from every box and from the paper edge
    (bx0, by0), (bx1, by1) = m.bounds
    paper = segments_of([(bx0, by0), (bx1, by0), (bx1, by1), (bx0, by1)], True)
    for ln in m.lines:
        for seg in ln.segments:
            pts = [seg[0], seg[1]]
            for o in boxes:
                for e in o.edges():
                    gap = min(min(point_segment_distance(p, e) for p in pts),
                              min(point_segment_distance(q, seg) for q in e))
                    assert gap >= 0.15, (ln.id, o.id, gap)
            assert min(point_segment_distance(p, e) for p in pts for e in paper) >= 0.15
    refs = json.loads((PAPER / "reference_marks.json").read_text())["marks"]
    assert len(refs) == 4


def test_paper_test_has_approach_room():
    """The pen is 0.1635 m ahead of the axle (W2's CAD) and the robot turns in place on the
    axle, 0.15 m of approach before the pen reaches the start. For each line, in at least one
    drawing direction, that turn point must be on the paper and its turning circle (footprint
    radius 0.182 m + 1 cm) clear of every box."""
    m = load_mission(PAPER / "mission.json")
    boxes = [o for o in m.obstacles if o.layer == "EQUIPMENT"]
    back, turn_r = 0.1635 + 0.15, 0.182 + 0.01
    for ln in m.lines:
        ok_dirs = []
        for a, b in ((ln.start, ln.end), (ln.end, ln.start)):
            length = math.dist(a, b)
            ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
            base = (a[0] - ux * back, a[1] - uy * back)
            clear = min(point_segment_distance(base, e) for o in boxes for e in o.edges())
            if m.in_bounds(*base) and clear >= turn_r:
                ok_dirs.append((base, round(clear, 3)))
        assert ok_dirs, f"{ln.id} has no room to turn onto its axis in either direction"


def test_paper_test_rw2_lidar_sees_non_parallel_faces():
    """From every 1 cm step of every line (lidar 0.141 m ahead of the pen, either direction)
    the simulated 720-bin lidar returns at least 3 box faces, not all parallel."""
    from floorplan.dxf_reader import read_dxf
    plan = read_dxf(str(PAPER / "paper_test.dxf"))
    a, b = landmark_segments(plan)
    worst = (99, 999.0)
    for ln in plan.lines:
        (x0, y0), (x1, y1) = ln.points[0], ln.points[-1]
        length = math.dist((x0, y0), (x1, y1))
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        for k in range(int(length / 0.01) + 1):
            px, py = x0 + ux * k * 0.01, y0 + uy * k * 0.01
            for sign in (1, -1):
                n, spread = face_check((px + sign * 0.141 * ux, py + sign * 0.141 * uy), a, b)
                worst = min(worst, (n, spread))
                assert n >= 3 and spread >= 20, (ln.id, k, n, spread)
    print("worst case: faces, spread", worst)


def test_paper_test_validates_clean():
    from floorplan.convert import check_report
    plan, _ = check_report(PAPER / "paper_test.dxf")
    assert plan.issues == [], [i.message for i in plan.issues]
    ring, source = plan_bounds(plan)
    assert source == "boundary"


# ----- the large plan -----

def test_factory_floor_converts(tmp_path):
    src = REPO / "maps" / "factory_floor" / "factory_floor.dxf"
    res = convert(src, tmp_path / "factory_floor")
    assert res.ok, res.errors
    m = load_mission(tmp_path / "factory_floor" / "mission.json")
    assert {"L1", "L2", "L3", "L4"} <= {ln.id for ln in m.lines}
    assert (m.dock.x, m.dock.y) == pytest.approx((3.0, 6.75))
    assert len(m.landmarks) == 10                            # the 10 perimeter columns
    meta, img = read_map(tmp_path / "factory_floor")
    assert cell_value(meta, img, 3.0, 6.75) == FREE           # dock is free space
    assert cell_value(meta, img, 0.0, 30.0) == OCCUPIED       # column A2 at the NW corner
    assert cell_value(meta, img, 20.0, 0.0) == OCCUPIED       # inner face of the south wall
    assert cell_value(meta, img, 20.0, 0.1) == FREE           # 10 cm into the hall
