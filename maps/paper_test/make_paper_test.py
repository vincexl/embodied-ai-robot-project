"""Generate paper_test.dxf, the real-world test drawing at paper scale (RW-1, decision D3).

Claude-written (2026-11-20), workstream W1. Uses ezdxf, not AutoCAD, so it runs in the
container:
    cd /workspace/project && python3 ../maps/paper_test/make_paper_test.py
    python3 -m floorplan.convert ../maps/paper_test/paper_test.dxf --out ../maps/paper_test/

Frame: meters, origin at the paper's lower-left corner, x along the 2.0 m side, y along the
1.5 m side. This is the map frame (FP-7). Tape the paper down, then place everything by
measuring from that corner.

Layers:
  BOUNDARY         the paper outline 2.0 x 1.5 m; the robot must stay inside it (SF-7).
                   It is not a wall: nothing stands there, so the lidar does not see it.
  EQUIPMENT        4 boxes, 0.25 m tall (XDATA OBJHEIGHT), taped to the paper. Two are turned
                   (25 and -20 deg) so the lidar always sees faces in more than two directions (RW-2).
  PLANNED_MARKING  4 lines, 0.55 to 0.85 m: two parallel, one diagonal, one at right angles
  ROBOT_START      dock pose (0.22, 0.62), heading +x
  REFERENCE_MARKS  4 marks R1..R4, 5 cm in from each corner (ground truth for section 4)
  COLUMNS, WALLS   present but empty (there are none on the paper)

Clearances (checked by the validator on every conversion): every line is at least 0.15 m
from every box and from the paper edge; the robot footprint is about 0.20 x 0.18 m.
"""
from __future__ import annotations

import math
from pathlib import Path

import ezdxf

OUT = Path(__file__).resolve().parent / "paper_test.dxf"
PAPER_W, PAPER_H = 2.0, 1.5
BOX_HEIGHT = 0.25                     # at least 0.20 m so the lidar (beam ~0.127 m) sees it
# (id, center x, center y, size along x, size along y, rotation deg)
BOXES = [
    ("BOX1", 0.24, 1.29, 0.24, 0.18, 0.0),
    ("BOX2", 1.76, 1.28, 0.24, 0.18, 25.0),
    ("BOX3", 1.76, 0.21, 0.24, 0.18, 0.0),
    ("BOX4", 0.24, 0.22, 0.24, 0.18, -20.0),
]
LINES = [
    ("L1", (0.45, 0.45), (1.30, 0.45)),   # 0.85 m, along x
    ("L2", (0.45, 0.80), (1.30, 0.80)),   # 0.85 m, parallel to L1
    ("L3", (0.50, 1.08), (1.25, 1.25)),   # 0.77 m, diagonal (about 13 deg)
    ("L4", (1.55, 0.50), (1.55, 1.05)),   # 0.55 m, along y
]
DOCK = (0.22, 0.62, 0.0)              # x, y, heading deg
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
