"""Draw the test factory floor plan in the running AutoCAD (plan view, meters).

Layout follows the concept sketch (receiving on the west, machining row on the
north, assembly benches in the middle and south, material racks on the east),
redrawn as plan-view footprints at real scale for the line-marking robot demo.

Robot-facing layers (read by the floorplan MCP server with ezdxf):
  PLANNED_MARKING  lines to paint, XDATA tag LINEMARK = L1..L4
  COLUMNS          landmarks for re-localization, tagged with grid ids
  EQUIPMENT        obstacles, tagged with equipment ids
  ROBOT_START      dock pose (3.0, 6.75) facing +x

Run with the autocad-mcp-server venv:
  ~/.claude/tools/autocad-mcp-server/.venv/Scripts/python.exe draw_factory_floor.py
"""
import math
import os
import sys
import time

import pythoncom
import win32com.client

sys.path.insert(0, os.path.expanduser("~/.claude/tools/autocad-mcp-server"))
from mcp_wrapper import XDATA_APP, _ensure_layer, _pt  # noqa: E402
from win32com.client import VARIANT  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "factory_floor")
LAYERS = {  # name: AutoCAD color index
    "WALLS": 7, "COLUMNS": 8, "DOORS": 30, "GRID": 9, "ZONES": 8,
    "EQUIPMENT": 5, "EQUIPMENT_DETAIL": 4, "ANNOTATION": 7, "TITLE": 7,
    "ROBOT_START": 3, "PLANNED_MARKING": 6,
}

def _settle(app, timeout=30.0):
    """Block until AutoCAD is idle; it rejects COM calls while opening or closing a document."""
    end = time.time() + timeout
    while time.time() < end:
        try:
            if app.GetAcadState().IsQuiescent:
                return
        except pythoncom.com_error:
            pass
        time.sleep(0.3)
    raise RuntimeError("AutoCAD stayed busy; finish any running command and retry")


pythoncom.CoInitialize()
app = win32com.client.GetActiveObject("AutoCAD.Application")
for d in list(app.Documents):  # close a previous run's copy so SaveAs can overwrite it
    if d.FullName.lower().startswith(OUT.lower()):
        d.Close(False)
        _settle(app)
doc = app.Documents.Add()
_settle(app)
doc.ActiveTextStyle.SetFont("Arial", False, False, 0, 34)  # TrueType renders the same in AutoCAD and ezdxf
ms = doc.ModelSpace
for name, color in LAYERS.items():
    _ensure_layer(doc, name, color)
for lt in ("DASHED", "DOT", "HIDDEN", "CENTER"):
    try:
        doc.Linetypes.Load(lt, "acad.lin")  # inch-based: 0.5-unit dash
    except pythoncom.com_error:
        pass  # already loaded
doc.SetVariable("LTSCALE", 0.6)  # ~0.3 m dashes
doc.SetVariable("INSUNITS", 6)  # drawing units = meters (DXF $INSUNITS)
doc.RegisteredApplications.Add(XDATA_APP)


# ---------- primitives ----------
def _set(ent, layer, tag=None, linetype=None, lt_scale=None):
    ent.Layer = layer
    if linetype:
        ent.Linetype = linetype
    if lt_scale:
        ent.LinetypeScale = lt_scale  # small parts need shorter dashes than the global LTSCALE
    if tag:
        ent.SetXData(
            VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_I2, (1001, 1000)),
            VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_VARIANT, (XDATA_APP, tag)),
        )
    return ent


def line(x1, y1, x2, y2, layer="EQUIPMENT_DETAIL", tag=None, lt=None, lts=None):
    return _set(ms.AddLine(_pt(x1, y1), _pt(x2, y2)), layer, tag, lt, lts)


def poly(pts, closed=False, layer="EQUIPMENT_DETAIL", tag=None, lt=None, bulges=None):
    """bulges: {vertex index: bulge}; 1.0 = semicircle, positive = counter-clockwise."""
    flat = tuple(float(v) for p in pts for v in p)
    pl = ms.AddLightWeightPolyline(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, flat))
    pl.Closed = closed
    for i, b in (bulges or {}).items():
        pl.SetBulge(i, b)
    return _set(pl, layer, tag, lt)


def rect(x, y, w, h, layer="EQUIPMENT_DETAIL", tag=None, lt=None):
    return poly([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], True, layer, tag, lt)


def circ(cx, cy, r, layer="EQUIPMENT_DETAIL", tag=None, lt=None, lts=None):
    return _set(ms.AddCircle(_pt(cx, cy), r), layer, tag, lt, lts)


def arc(cx, cy, r, a0, a1, layer="DOORS"):  # angles in degrees, counter-clockwise
    return _set(ms.AddArc(_pt(cx, cy), r, math.radians(a0), math.radians(a1)), layer)


def text(s, x, y, h=0.4, layer="ANNOTATION", rot=0.0):
    t = ms.AddText(s, _pt(x, y), h)
    t.Alignment = 10  # middle-center
    t.TextAlignmentPoint = _pt(x, y)
    t.Rotation = math.radians(rot)
    return _set(t, layer)


# ---------- equipment symbols (plan view) ----------
def cnc_mill(x, y, tag):  # 5.0 x 3.0 footprint
    rect(x, y + 0.3, 4.0, 2.7, "EQUIPMENT", tag)          # enclosure
    rect(x + 0.5, y + 0.8, 3.0, 1.7)                       # work area
    rect(x + 0.8, y + 1.2, 2.4, 0.9)                       # table
    for i in range(1, 4):
        line(x + 0.8, y + 1.2 + i * 0.225, x + 3.2, y + 1.2 + i * 0.225)
    circ(x + 2.0, y + 1.65, 0.35)                          # spindle head
    circ(x + 2.0, y + 1.65, 0.12)
    line(x + 2.0, y + 0.3, x + 2.0, y + 0.8)               # door split
    rect(x + 1.5, y, 1.0, 0.3)                             # chip conveyor
    for i in range(1, 5):
        line(x + 1.5 + i * 0.2, y, x + 1.5 + i * 0.2, y + 0.3)
    rect(x + 4.15, y + 0.7, 0.85, 1.6, "EQUIPMENT")        # control pendant
    rect(x + 4.25, y + 1.75, 0.65, 0.42)                   # screen
    for r in range(4):
        for c in range(3):
            rect(x + 4.3 + c * 0.2, y + 0.8 + r * 0.22, 0.14, 0.14)


def lathe(x, y, tag):  # 7.5 x 2.0 footprint
    rect(x, y, 1.6, 2.0, "EQUIPMENT", tag)                 # headstock
    rect(x + 0.2, y + 1.3, 0.8, 0.5)                       # control screen
    for i in range(3):
        circ(x + 0.35 + i * 0.3, y + 0.6, 0.1)             # knobs
    rect(x + 1.6, y + 0.5, 5.6, 1.0, "EQUIPMENT", tag)     # bed
    circ(x + 1.95, y + 1.0, 0.45)                          # chuck
    circ(x + 1.95, y + 1.0, 0.18)
    rect(x + 3.6, y + 0.2, 1.2, 1.6)                       # carriage
    rect(x + 3.95, y + 0.85, 0.5, 0.3)                     # tool post
    circ(x + 4.2, y + 0.4, 0.15)                           # handwheel
    rect(x + 5.9, y + 0.6, 1.0, 0.8)                       # tailstock
    line(x + 5.5, y + 1.0, x + 5.9, y + 1.0)               # quill
    line(x + 1.6, y + 0.35, x + 7.2, y + 0.35)             # lead screw


def drill_press(x, y, tag):
    """Floor drill press, top view. Base 1.3 x 1.7; belt guard/motor overhang the back to y+1.96.
    Front (operator side) faces -y. Only visible edges are drawn solid: the table shows where it
    sticks out from under the head, and parts hidden below the head are dashed (HIDDEN)."""
    cx = x + 0.65
    sy = y + 0.78                                          # spindle axis = table center
    my = y + 1.72                                          # motor axis
    hf, hb, hw, gw = y + 0.62, y + 1.5, 0.34, 0.24         # head front/back, head and guard half-widths
    # base plate with chamfered front corners, anchor holes and T-slots
    poly([(x + 0.08, y), (x + 1.22, y), (x + 1.3, y + 0.08), (x + 1.3, y + 1.7),
          (x, y + 1.7), (x, y + 0.08)], True, "EQUIPMENT", tag)
    for hx, hy in ((0.1, 0.12), (1.2, 0.12), (0.1, 1.6), (1.2, 1.6)):
        circ(x + hx, y + hy, 0.035)
    for sx in (-0.2, 0.2):
        for dx in (-0.025, 0.025):
            line(cx + sx + dx, y + 0.08, cx + sx + dx, y + 0.3)
    # round work table: outer edge and rim visible outside the head, slots outside the guard
    for r in (0.45, 0.41):
        a = math.degrees(math.acos(hw / r))                # where the circle passes under the head sides
        arc(cx, sy, r, 180 - a, 360 + a, "EQUIPMENT_DETAIL")
    for ang in (225, 270, 315):
        t = math.radians(ang)
        ux, uy, nx, ny = math.cos(t), math.sin(t), -math.sin(t), math.cos(t)
        for off in (-0.02, 0.02):
            line(cx + 0.26 * ux + off * nx, sy + 0.26 * uy + off * ny,
                 cx + 0.38 * ux + off * nx, sy + 0.38 * uy + off * ny)
    # hidden below the head: column and motor
    circ(cx, y + 1.35, 0.09, lt="HIDDEN", lts=0.15)
    circ(cx, my, 0.2, lt="HIDDEN", lts=0.15)
    # head casting, broken where the belt guard covers it
    gx = math.sqrt(gw ** 2 - (sy - hf) ** 2)               # guard front edge crosses the head front here
    for sgn in (-1, 1):
        poly([(cx + sgn * gx, hf), (cx + sgn * 0.3, hf), (cx + sgn * hw, hf + 0.08),
              (cx + sgn * hw, hb), (cx + sgn * gw, hb)])
    # belt guard on top: round-ended cover from spindle pulley to motor pulley
    poly([(cx + gw, sy), (cx + gw, my), (cx - gw, my), (cx - gw, sy)], True,
         bulges={1: 1.0, 3: 1.0})
    line(cx - gw, my - 0.35, cx + gw, my - 0.35)           # cover hinge
    circ(cx, sy - 0.12, 0.03)                              # cover knob
    rect(cx - 0.1, sy + 0.2, 0.2, 0.08)                    # nameplate
    for i in range(4):                                     # motor vents
        vy = my + 0.02 + i * 0.04
        line(cx - 0.12, vy, cx + 0.12, vy)
    line(cx - 0.3, sy, cx + 0.3, sy, lt="CENTER", lts=0.1)  # spindle centerline
    # right side: three-spoke feed handle, table-height crank
    hx, hy = cx + 0.39, y + 1.15
    rect(cx + hw, hy - 0.06, 0.05, 0.12)                   # hub boss
    circ(hx, hy, 0.05)
    for ex, ey in ((0.42, 0.0), (0.3, 0.28), (0.3, -0.28)):
        line(hx, hy, hx + ex, hy + ey)
        circ(hx + ex, hy + ey, 0.04)
    line(cx + hw, y + 1.45, cx + 0.48, y + 1.45)           # crank shaft
    line(cx + 0.48, y + 1.45, cx + 0.48, y + 1.36)         # crank arm
    circ(cx + 0.48, y + 1.36, 0.035)
    # left side: depth stop with scale, start/stop switch box
    rect(cx - 0.4, y + 1.02, 0.06, 0.22)
    for i in range(1, 4):
        line(cx - 0.4, y + 1.02 + i * 0.055, cx - 0.37, y + 1.02 + i * 0.055)
    rect(cx - 0.47, y + 1.28, 0.13, 0.2)
    circ(cx - 0.405, y + 1.43, 0.025)                      # start
    circ(cx - 0.405, y + 1.34, 0.025)                      # stop
    # gooseneck work light off the front-left of the head
    arc(cx - hw, hf, 0.2, 180, 270, "EQUIPMENT_DETAIL")
    circ(cx - hw, hf - 0.2, 0.05)
    # anti-fatigue mat at the operator position
    rect(x - 0.1, y - 0.95, 1.5, 0.8)
    for i in range(1, 8):
        line(x - 0.02, y - 0.95 + i * 0.1, x + 1.32, y - 0.95 + i * 0.1)


def tool_cabinet(x, y, w, h, tag, drawers=6):
    rect(x, y, w, h, "EQUIPMENT", tag)
    horizontal = w >= h
    for i in range(1, drawers):
        if horizontal:
            line(x + i * w / drawers, y, x + i * w / drawers, y + h)
        else:
            line(x, y + i * h / drawers, x + w, y + i * h / drawers)


def bench(x, y, tag, label):  # 3.6 x 1.0 top, pegboard behind (north), stool south
    rect(x, y, 3.6, 1.0, "EQUIPMENT", tag)
    rect(x, y + 1.0, 3.6, 0.25)                            # pegboard
    line(x + 0.1, y + 1.125, x + 3.5, y + 1.125, lt="DOT")
    rect(x + 2.8, y + 0.05, 0.7, 0.9)                      # drawer unit
    for i in range(1, 4):
        line(x + 2.8, y + 0.05 + i * 0.225, x + 3.5, y + 0.05 + i * 0.225)
    rect(x + 0.3, y + 0.55, 0.45, 0.3)                     # parts bin
    for i in range(3):
        circ(x + 2.2 + i * 0.15, y + 0.75, 0.04)           # drivers
    circ(x + 1.8, y - 0.45, 0.25)                          # stool
    circ(x + 1.8, y - 0.45, 0.08)
    text(label, x + 1.8, y - 1.05, 0.4)


def wip_cart(x, y, tag, s=0.9):
    rect(x, y, s, s, "EQUIPMENT", tag)
    rect(x + 0.08, y + 0.08, s - 0.16, s - 0.16)
    text("WIP", x + s / 2, y + s * 0.62, 0.2)
    text("CART", x + s / 2, y + s * 0.34, 0.2)


def material_rack(x, y, tag, bays=4, w=1.1, h=5.0):
    rect(x, y, w, h, "EQUIPMENT", tag)
    line(x + 0.1, y, x + 0.1, y + h)
    line(x + w - 0.1, y, x + w - 0.1, y + h)
    for i in range(1, bays):
        line(x + 0.1, y + i * h / bays, x + w - 0.1, y + i * h / bays)
    text("MATERIAL", x - 1.6, y + h / 2 + 0.3, 0.4)
    text("RACKS", x - 1.6, y + h / 2 - 0.3, 0.4)


def pallet(x, y, tag, w=1.2, h=1.6):
    rect(x, y, w, h, "EQUIPMENT", tag)
    for i in range(1, 7):
        line(x + 0.08, y + i * h / 7, x + w - 0.08, y + i * h / 7)


def inspection_bench(x, y, tag):  # 4.2 x 1.0
    rect(x, y, 4.2, 1.0, "EQUIPMENT", tag)
    rect(x + 1.6, y + 0.5, 0.7, 0.4)                       # monitor
    line(x + 1.85, y + 0.5, x + 2.05, y + 0.5)
    rect(x + 1.65, y + 0.1, 0.6, 0.25)                     # keyboard
    circ(x + 3.1, y + 0.55, 0.18)                          # microscope
    circ(x + 3.1, y + 0.55, 0.06)
    line(x + 3.1, y + 0.73, x + 3.3, y + 0.9)
    rect(x + 0.3, y + 0.3, 0.2, 0.4)                       # switch box
    rect(x + 3.55, y + 0.05, 0.6, 0.9)                     # drawers
    circ(x + 2.1, y - 0.45, 0.25)                          # stool
    circ(x + 2.1, y - 0.45, 0.08)
    text("INSPECTION", x + 2.1, y - 1.05, 0.4)


# ---------- building shell ----------
W, H, T = 48.0, 30.0, 0.35
# inner and outer wall faces, with openings: west double door y 16-19, east door y 1.5-2.5
for o in (0.0, T):
    poly([(-o, 19), (-o, H + o), (W + o, H + o), (W + o, 2.5)], layer="WALLS")
    poly([(W + o, 1.5), (W + o, -o), (-o, -o), (-o, 16)], layer="WALLS")
for yy in (16, 19):
    line(-T, yy, 0, yy, "WALLS")
for yy in (1.5, 2.5):
    line(W, yy, W + T, yy, "WALLS")

# west double door (swings out), east personnel door (swings in)
line(-T, 16, -T - 1.5, 16, "DOORS"); arc(-T, 16, 1.5, 90, 180)
line(-T, 19, -T - 1.5, 19, "DOORS"); arc(-T, 19, 1.5, 180, 270)
line(W, 1.5, W - 1.0, 1.5, "DOORS"); arc(W, 1.5, 1.0, 90, 180)

# perimeter columns + grid bubbles (letters along x at 12 m, 1 = south wall, 2 = north wall)
for i, gx in enumerate((0, 12, 24, 36, 48)):
    letter = "ABCDE"[i]
    for row, gy in (("1", -T / 2), ("2", H + T / 2)):
        rect(gx - 0.3, gy - 0.3, 0.6, 0.6, "COLUMNS", f"{letter}{row}")
    circ(gx, -1.7, 0.55, "GRID")
    text(letter, gx, -1.7, 0.5, "GRID")
for row, gy in (("1", 0), ("2", H)):
    circ(-3.2, gy, 0.55, "GRID")
    text(row, -3.2, gy, 0.5, "GRID")

# ---------- work zones (existing dashed floor zones) ----------
ZONES = [  # x, y, w, h
    (8.5, 20.5, 11.0, 9.0), (20.5, 20.5, 12.5, 9.0), (34.0, 20.5, 6.0, 9.0),   # machining row
    (8.5, 12.0, 10.0, 5.0), (19.5, 12.0, 10.0, 5.0), (30.5, 12.0, 9.5, 5.0),   # assembly row
    (8.5, 0.5, 10.0, 8.0), (19.5, 0.5, 10.0, 8.0), (30.5, 0.5, 9.5, 8.0),      # south row
]
for z in ZONES:
    rect(*z, layer="ZONES", lt="DASHED")
line(6.0, 0.5, 6.0, 29.5, "ZONES", lt="DASHED")    # receiving strip edge
line(42.5, 0.5, 42.5, 29.5, "ZONES", lt="DASHED")  # rack strip edge

text("AISLE", 24.25, 18.75, 0.5)
text("AISLE", 24.25, 10.25, 0.5)
text("AISLE", 7.25, 15.0, 0.5, rot=90)
text("AISLE", 40.75, 15.0, 0.5, rot=90)

# ---------- equipment ----------
# receiving strip (west)
pallet(1.0, 25.0, "PALLET-IN-1"); pallet(2.6, 25.0, "PALLET-IN-2")
text("INCOMING", 2.4, 24.2, 0.4); text("PALLETS", 2.4, 23.6, 0.4)
text("RECEIVING", 3.0, 20.8, 0.5)
pallet(1.0, 12.3, "PALLET-OUT-1"); pallet(2.6, 12.3, "PALLET-OUT-2")
text("OUTGOING", 2.4, 11.5, 0.4); text("PALLETS", 2.4, 10.9, 0.4)
tool_cabinet(0.3, 1.2, 0.8, 2.6, "TOOLCAB-2", drawers=7)
text("TOOL", 2.5, 3.0, 0.4); text("CABINET", 2.5, 2.4, 0.4)

# machining row (north)
cnc_mill(11.5, 24.0, "CNC-1"); text("CNC MILL", 14.0, 23.2, 0.45)
lathe(21.5, 25.0, "LATHE-1"); text("LATHE", 25.25, 24.2, 0.45)
tool_cabinet(30.3, 24.2, 1.3, 2.4, "TOOLCAB-1", drawers=6)
text("TOOL", 30.95, 23.5, 0.35); text("CABINET", 30.95, 23.0, 0.35)
drill_press(36.35, 25.2, "DRILL-1"); text("DRILL PRESS", 37.0, 23.7, 0.45)

# assembly row (middle)
for n, zx in ((1, 8.5), (2, 19.5), (3, 30.5)):
    bench(zx + 3.2, 14.3, f"BENCH-{n}", f"ASSEMBLY BENCH {n}")
wip_cart(18.55, 13.8, "WIP-1")
wip_cart(29.55, 13.8, "WIP-2")

# south row
cnc_mill(11.5, 3.75, "CNC-2"); text("CNC MILL", 14.0, 1.9, 0.45)
bench(21.2, 6.0, "BENCH-4", "ASSEMBLY BENCH 4")
bench(21.2, 2.2, "BENCH-5", "ASSEMBLY BENCH 5")
wip_cart(26.8, 5.9, "WIP-3")
wip_cart(26.8, 2.1, "WIP-4")
bench(32.2, 6.0, "BENCH-6", "ASSEMBLY BENCH 6")
inspection_bench(31.2, 2.2, "INSPECT-1")
tool_cabinet(37.6, 1.2, 1.2, 2.4, "TOOLCAB-3", drawers=6)

# material racks (east)
for i, ry in enumerate((23.0, 12.5, 4.0)):
    material_rack(46.4, ry, f"RACK-{i + 1}")

# ---------- robot ----------
rect(0.2, 6.0, 1.0, 1.5, "EQUIPMENT", "DOCK")
text("ROBOT", 1.9, 8.6, 0.35); text("DOCK", 1.9, 8.1, 0.35)
circ(3.0, 6.75, 0.3, "ROBOT_START", "START")
line(3.0, 6.75, 4.0, 6.75, "ROBOT_START", "START_HEADING")

# ---------- planned line marking ----------
line(8.5, 20.0, 40.0, 20.0, "PLANNED_MARKING", "L1")          # main aisle, north edge
line(8.5, 17.5, 40.0, 17.5, "PLANNED_MARKING", "L2")          # main aisle, south edge
line(41.25, 29.5, 41.25, 0.5, "PLANNED_MARKING", "L3")        # east aisle centerline (far test)
poly([(10.5, 2.6), (17.3, 2.6), (17.3, 7.4), (10.5, 7.4)], True,
     "PLANNED_MARKING", "L4")                                  # keep-out box, CNC-2
text("L1", 8.0, 20.0, 0.4); text("L2", 8.0, 17.5, 0.4)
text("L3", 41.25, 30.0 - 0.1, 0.4); text("L4", 10.1, 2.6, 0.4)

# ---------- border + title block ----------
rect(-5.0, -8.0, 57.5, 41.0, "TITLE")
rect(34.0, -7.6, 18.2, 5.0, "TITLE")
line(34.0, -4.3, 52.2, -4.3, "TITLE")
line(34.0, -6.0, 52.2, -6.0, "TITLE")
text("FACTORY FLOOR PLAN", 43.1, -3.45, 0.9, "TITLE")
text("TEST LAYOUT - LINE-MARKING ROBOT", 43.1, -5.15, 0.55, "TITLE")
text("UNITS: METERS  ORIGIN: INNER SW CORNER", 43.1, -6.8, 0.45, "TITLE")

app.ZoomExtents()
doc.SaveAs(OUT + ".dxf", 65)   # DXF first, then DWG, so the open document ends as the DWG
doc.SaveAs(OUT + ".dwg", 64)
print("saved", OUT + ".dwg / .dxf,", ms.Count, "entities")
