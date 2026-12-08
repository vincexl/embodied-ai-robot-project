"""Generate paper_test.dxf, the real-world test drawing at paper scale (RW-1, decision D3).

SUPERSEDED 2026-11-22: the master is now paper_test.dwg, drawn in AutoCAD by
draw_paper_test_autocad.ps1, and paper_test.dxf is AutoCAD's export. Running this script
would overwrite that export; keep it only as the record of the geometry (identical, updated
2026-11-23 to the 2.0 x 0.88 m sheet for the 36 in paper roll).

Claude-written (2026-11-20), workstream W1. Uses ezdxf, not AutoCAD, so it runs in the
container:
    cd /workspace/project && python3 ../maps/paper_test/make_paper_test.py
    python3 -m floorplan.convert ../maps/paper_test/paper_test.dxf --out ../maps/paper_test/

Frame: meters, origin at the paper's lower-left corner, x along the 2.0 m side, y along the
1.5 m side. This is the map frame (FP-7). Tape the paper down, then place everything by
measuring from that corner.

Layers:
  BOUNDARY         the paper outline 2.0 x 0.88 m (36 in roll, 2026-11-23); the robot must stay inside it (SF-7).
                   It is not a wall: nothing stands there, so the lidar does not see it.
  EQUIPMENT        4 boxes, 102 x 133 mm, 175 mm tall (XDATA OBJHEIGHT), taped to the paper
                   (changed 2026-11-21 from 0.20 x 0.16 x 0.25 m to boxes that can be bought;
                   centres and turns unchanged). Two are turned
                   (20 and 25 deg) so the lidar always sees faces in more than two directions (RW-2).
  PLANNED_MARKING  4 lines, 0.31 to 0.60 m: two parallel, one diagonal, one at right angles
  ROBOT_START      dock pose (0.22, 0.44), heading +x
  REFERENCE_MARKS  4 marks R1..R4, 5 cm in from each corner (ground truth for section 4)
  COLUMNS, WALLS   present but empty (there are none on the paper)

Clearances (checked by the validator on every conversion): every line is at least 0.15 m
from every box and from the paper edge. W3's planner (CAD footprint, pen 0.1635 m ahead of
the axle) plans all four lines with a 0.15 m approach; see project/floorplan/VERIFICATION.md.
"""
from __future__ import annotations

import math
from pathlib import Path

import ezdxf

OUT = Path(__file__).resolve().parent / "paper_test.dxf"
PAPER_W, PAPER_H = 2.0, 0.88
BOX_HEIGHT = 0.175                    # above the lidar beam (~0.127 m above the floor), SF-6
BOX_LONG, BOX_SHORT = 0.133, 0.102    # the boxes bought (102 x 133 x 175 mm)
# (id, center x, center y, size along x, size along y, rotation deg)
BOXES = [
    ("BOX1", 0.17, 0.73, BOX_LONG, BOX_SHORT, 20.0),     # long side along x
    ("BOX2", 1.83, 0.73, BOX_LONG, BOX_SHORT, 25.0),
    ("BOX3", 1.85, 0.15, BOX_SHORT, BOX_LONG, 0.0),      # long side along y
    ("BOX4", 0.17, 0.15, BOX_LONG, BOX_SHORT, 0.0),
]
# Pen-tip coordinates. The pen is 0.1635 m AHEAD of the axle (W2's CAD offsets) and the robot
# turns in place on the axle, so each line needs about 0.31 m of open axis behind its start
# (0.1635 + 0.15 approach) with a 0.19 m turning circle there clear of boxes and paper edge.
LINES = [
    ("L1", (0.45, 0.25), (1.05, 0.25)),   # 0.60 m, along x (S4 needs > 0.53 m)
    ("L2", (0.40, 0.65), (0.80, 0.65)),   # 0.40 m, parallel to L1, shifted left (S3: part of it
                                          # > SF-4 + box + footprint from the robot parked after L1)
    ("L3", (1.38, 0.26), (1.72, 0.50)),   # 0.42 m, diagonal (about 35 deg)
    ("L4", (1.20, 0.42), (1.20, 0.73)),   # 0.31 m, along y. Was (1.20, 0.34)-(1.20, 0.72) until
                                          # 2026-11-29: its run-up start put the axle 2.7 cm from the
                                          # paper edge, and the turn there slipped off the sheet on the
                                          # real car. Now the axle starts 10.7 cm inside, and the line
                                          # ends 15 cm from the top edge (0.38 m no longer fits both).
]
DOCK = (0.22, 0.44, 0.0)              # x, y, heading deg
REF_INSET = 0.05
LAYERS = {"BOUNDARY": 4, "WALLS": 7, "EQUIPMENT": 5, "COLUMNS": 8, "ROBOT_START": 3,
          "PLANNED_MARKING": 6, "REFERENCE_MARKS": 1, "ANNOTATION": 7}


def box_corners(cx: float, cy: float, sx: float, sy: float, deg: float) -> list[tuple[float, float]]:
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    half = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
    return [(cx + c * x - s * y, cy + s * x + c * y) for x, y in half]


def tag(entity, text: str) -> None:
    entity.set_xdata("LINEMARK", [(1000, text)])


def main() -> None:
    doc = ezdxf.new("R2010", setup=True)
    doc.header["$INSUNITS"] = 6           # meters (FP-2)
    doc.header["$MEASUREMENT"] = 1        # metric
    doc.appids.add("LINEMARK")
    doc.appids.add("OBJHEIGHT")
    for name, color in LAYERS.items():
        doc.layers.add(name, color=color)
    msp = doc.modelspace()

    msp.add_lwpolyline([(0, 0), (PAPER_W, 0), (PAPER_W, PAPER_H), (0, PAPER_H)], close=True,
                       dxfattribs={"layer": "BOUNDARY"})

    for bid, cx, cy, sx, sy, deg in BOXES:
        box = msp.add_lwpolyline(box_corners(cx, cy, sx, sy, deg), close=True,
                                 dxfattribs={"layer": "EQUIPMENT"})
        tag(box, bid)
        box.set_xdata("OBJHEIGHT", [(1040, BOX_HEIGHT)])
        msp.add_text(bid, height=0.03, dxfattribs={"layer": "ANNOTATION"}).set_placement(
            (cx, cy), align=ezdxf.enums.TextEntityAlignment.MIDDLE_CENTER)

    for lid, a, b in LINES:
        tag(msp.add_line(a, b, dxfattribs={"layer": "PLANNED_MARKING"}), lid)

    x, y, heading = DOCK
    tag(msp.add_circle((x, y), 0.05, dxfattribs={"layer": "ROBOT_START"}), "START")
    h = math.radians(heading)
    tag(msp.add_line((x, y), (x + 0.12 * math.cos(h), y + 0.12 * math.sin(h)),
                     dxfattribs={"layer": "ROBOT_START"}), "START_HEADING")

    corners = [(REF_INSET, REF_INSET), (PAPER_W - REF_INSET, REF_INSET),
               (PAPER_W - REF_INSET, PAPER_H - REF_INSET), (REF_INSET, PAPER_H - REF_INSET)]
    for k, (rx, ry) in enumerate(corners, start=1):
        tag(msp.add_point((rx, ry), dxfattribs={"layer": "REFERENCE_MARKS"}), f"R{k}")
        for dx, dy in ((0.02, 0), (0, 0.02)):  # a 4 cm cross to draw on the paper
            msp.add_line((rx - dx, ry - dy), (rx + dx, ry + dy), dxfattribs={"layer": "REFERENCE_MARKS"})

    doc.saveas(OUT)
    print(f"saved {OUT}")


if __name__ == "__main__":
    main()
