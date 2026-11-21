"""Generate production_floor.dxf: a section of a production floor at 1:10, on the same paper.

Claude-written, 2026-11-21. Same conventions and conversion as maps/paper_test (ezdxf, runs in
the container):
    cd /workspace/project && python3 ../maps/production_floor/make_production_floor.py
    python3 -m floorplan.convert ../maps/production_floor/production_floor.dxf --out ../maps/production_floor/

Scale 1:10. The 2.0 x 1.5 m sheet is a 20 x 15 m bay of a machining area:
  - three machines along the back wall and a material rack in the front corner: the four
    102 x 133 x 175 mm boxes (1.0 x 1.3 m footprints at full scale), on EQUIPMENT;
  - a main pedestrian walkway across the bay (1.2 m wide at full scale, 0.12 m here), two
    edge lines W1, W2;
  - a cross walkway from the main walkway to the front wall (door), two edge lines C1, C2;
  - an operator work zone in front of each machine (3.4 x 1.0 m at full scale), closed
    rectangles Z1..Z3 (one line id, four strokes each);
  - a staging zone beside the rack, rectangle S1.
Frame: meters, origin at the paper's lower-left corner, x along the 2.0 m side (FP-7).

Robot constraints the layout respects (checked by the floor-plan validator and W3's planner):
every line at least 0.15 m from every box and from the paper edge; each stroke has 0.31 m of
open axis behind one of its ends (pen 0.1635 m ahead of the axle + 0.15 m approach) inside
the paper (a rectangle's sides each start at a corner, so every zone corner has ~0.31 m of
paper beyond it); parallel lines at least 0.12 m apart, so the wheels (0.067 m either side of the
pen's track) never roll on the line just drawn.
"""
from __future__ import annotations

import math
from pathlib import Path

import ezdxf

OUT = Path(__file__).resolve().parent / "production_floor.dxf"
PAPER_W, PAPER_H = 2.0, 1.5
SCALE = 10                              # 1:10
BOX_HEIGHT = 0.175                      # the boxes bought: 102 x 133 x 175 mm
BOX_LONG, BOX_SHORT = 0.133, 0.102
# (id, centre x, centre y, size along x, size along y, rotation deg, full-scale meaning)
BOXES = [
    ("M1", 0.51, 1.32, BOX_LONG, BOX_SHORT, 0.0, "CNC mill"),
    ("M2", 1.00, 1.32, BOX_LONG, BOX_SHORT, 0.0, "CNC lathe"),
    ("M3", 1.49, 1.32, BOX_LONG, BOX_SHORT, 0.0, "grinder"),
    ("RACK", 1.85, 0.42, BOX_SHORT, BOX_LONG, 0.0, "material rack"),
]
WALK_Y = (0.66, 0.78)                   # main walkway edges, 0.12 m apart (1.2 m full scale)
CROSS_X = (0.94, 1.06)                  # cross walkway edges
ZONE_Y = (0.90, 1.00)                   # operator zones in front of M1..M3: 0.10 m deep
ZONE_HALF_W = 0.17                      # 0.34 m wide (3.4 m full scale); zones 0.15 m apart

LINES = [
    ("W1", [(0.40, WALK_Y[0]), (1.82, WALK_Y[0])]),          # main walkway, front edge
    ("W2", [(0.40, WALK_Y[1]), (1.82, WALK_Y[1])]),          # main walkway, back edge
    ("C1", [(CROSS_X[0], 0.18), (CROSS_X[0], WALK_Y[0])]),   # cross walkway to the door
    ("C2", [(CROSS_X[1], 0.18), (CROSS_X[1], WALK_Y[0])]),
]
for k, (_mid, cx, _cy, *_rest) in enumerate(BOXES[:3], start=1):
    x0, x1 = cx - ZONE_HALF_W, cx + ZONE_HALF_W
    LINES.append((f"Z{k}", [(x0, ZONE_Y[0]), (x1, ZONE_Y[0]), (x1, ZONE_Y[1]), (x0, ZONE_Y[1]), (x0, ZONE_Y[0])]))
LINES.append(("S1", [(1.18, 0.32), (1.38, 0.32), (1.38, 0.52), (1.18, 0.52), (1.18, 0.32)]))   # staging zone
DOCK = (0.22, 0.40, 0.0)                # x, y, heading deg: front-left corner, facing along the walkway
REF_INSET = 0.05
LAYERS = {"BOUNDARY": 4, "WALLS": 7, "EQUIPMENT": 5, "COLUMNS": 8, "ROBOT_START": 3,
          "PLANNED_MARKING": 6, "REFERENCE_MARKS": 1, "ANNOTATION": 7}


def box_corners(cx: float, cy: float, sx: float, sy: float, deg: float) -> list[tuple[float, float]]:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [(cx + c * dx - s * dy, cy + s * dx + c * dy)
            for dx, dy in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]


def tag(entity, text: str) -> None:
    entity.set_xdata("LINEMARK", [(1000, text)])


def main() -> None:
    doc = ezdxf.new("R2010", setup=True)
    doc.header["$INSUNITS"] = 6                 # meters
    doc.appids.add("LINEMARK")
    doc.appids.add("OBJHEIGHT")
    for name, color in LAYERS.items():
        doc.layers.add(name, color=color)
    msp = doc.modelspace()

    msp.add_lwpolyline([(0, 0), (PAPER_W, 0), (PAPER_W, PAPER_H), (0, PAPER_H)], close=True,
                       dxfattribs={"layer": "BOUNDARY"})
    for bid, cx, cy, sx, sy, deg, meaning in BOXES:
        box = msp.add_lwpolyline(box_corners(cx, cy, sx, sy, deg), close=True, dxfattribs={"layer": "EQUIPMENT"})
        tag(box, bid)
        box.set_xdata("OBJHEIGHT", [(1040, BOX_HEIGHT)])
        msp.add_text(f"{bid} {meaning}", height=0.025, dxfattribs={"layer": "ANNOTATION"}).set_placement(
            (cx, cy + 0.10), align=ezdxf.enums.TextEntityAlignment.MIDDLE_CENTER)

    for lid, pts in LINES:
        if len(pts) == 2:
            tag(msp.add_line(pts[0], pts[1], dxfattribs={"layer": "PLANNED_MARKING"}), lid)
        else:
            closed = pts[0] == pts[-1]
            tag(msp.add_lwpolyline(pts[:-1] if closed else pts, close=closed,
                                   dxfattribs={"layer": "PLANNED_MARKING"}), lid)

    x, y, heading = DOCK
    tag(msp.add_circle((x, y), 0.05, dxfattribs={"layer": "ROBOT_START"}), "START")
    h = math.radians(heading)
    tag(msp.add_line((x, y), (x + 0.12 * math.cos(h), y + 0.12 * math.sin(h)),
                     dxfattribs={"layer": "ROBOT_START"}), "START_HEADING")

    corners = [(REF_INSET, REF_INSET), (PAPER_W - REF_INSET, REF_INSET),
               (PAPER_W - REF_INSET, PAPER_H - REF_INSET), (REF_INSET, PAPER_H - REF_INSET)]
    for k, (rx, ry) in enumerate(corners, start=1):
        tag(msp.add_point((rx, ry), dxfattribs={"layer": "REFERENCE_MARKS"}), f"R{k}")
        for dx, dy in ((0.02, 0), (0, 0.02)):
            msp.add_line((rx - dx, ry - dy), (rx + dx, ry + dy), dxfattribs={"layer": "REFERENCE_MARKS"})

    msp.add_text(f"Production floor section, scale 1:{SCALE} ({PAPER_W * SCALE:.0f} x {PAPER_H * SCALE:.0f} m)",
                 height=0.03, dxfattribs={"layer": "ANNOTATION"}).set_placement(
        (1.0, 0.56), align=ezdxf.enums.TextEntityAlignment.MIDDLE_CENTER)
    doc.saveas(OUT)
    print(f"saved {OUT}")


if __name__ == "__main__":
    main()
