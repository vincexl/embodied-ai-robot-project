"""Read a floor-plan DXF into plain Python objects, following the FP-3 layer convention.

Claude-written (2026-11-20), workstream W1. Covers FP-1 (DXF R2000 or later), FP-2 (units
from $INSUNITS), FP-3 (layers) and FP-5 (supported entities). Geometry checks that need the
whole plan live in validate.py.

Layer convention (the one maps/factory_floor/draw_factory_floor.py uses, plus two layers for
the paper test):
  PLANNED_MARKING  lines to draw: LINE, or LWPOLYLINE/POLYLINE with straight segments. The id
                   is the XDATA tag of app LINEMARK; untagged lines get L1, L2, ... in drawing
                   order (skipping ids already taken).
  WALLS            obstacles, extruded 0.5 m in the world
  EQUIPMENT        obstacles and lidar landmarks (the taped boxes on the paper test), 0.3 m
                   unless the entity has XDATA app OBJHEIGHT (height in drawing units)
  COLUMNS          landmarks (also obstacles), 0.5 m
  ROBOT_START      dock pose: a CIRCLE for the position, a LINE from it for the heading
  BOUNDARY         optional closed polyline: the area the robot must not leave (SF-7), for
                   example the paper sheet. Not an obstacle.
  REFERENCE_MARKS  optional POINTs or CIRCLEs (tagged R1, R2, ... with LINEMARK) at known
                   coordinates, the ground truth for measuring drawn lines (section 4)
Every other layer is ignored.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import ezdxf
from ezdxf import path as ezpath

from .geometry import Point, circle_polygon

LAYER_MARKING = "PLANNED_MARKING"
LAYER_WALLS = "WALLS"
LAYER_EQUIPMENT = "EQUIPMENT"
LAYER_COLUMNS = "COLUMNS"
LAYER_START = "ROBOT_START"
LAYER_BOUNDARY = "BOUNDARY"
LAYER_REFS = "REFERENCE_MARKS"
OBSTACLE_LAYERS = (LAYER_WALLS, LAYER_EQUIPMENT, LAYER_COLUMNS)
ROBOT_LAYERS = (LAYER_MARKING, *OBSTACLE_LAYERS, LAYER_START, LAYER_BOUNDARY, LAYER_REFS)

TAG_APP = "LINEMARK"       # XDATA app holding ids (same as floorplan_server.py)
HEIGHT_APP = "OBJHEIGHT"   # XDATA app holding an obstacle height, in drawing units
DEFAULT_HEIGHT_M = {LAYER_WALLS: 0.5, LAYER_EQUIPMENT: 0.3, LAYER_COLUMNS: 0.5}

# $INSUNITS code -> (name, meters per drawing unit). FP-2 accepts mm, cm and m only.
UNITS = {4: ("mm", 0.001), 5: ("cm", 0.01), 6: ("m", 1.0)}
MIN_DXF_VERSION = "AC1015"  # R2000
FLATTEN_TOL_M = 0.005       # chord error when an obstacle polyline has arc (bulge) segments


@dataclass
class Issue:
    level: str      # "error" or "warning"
    code: str       # short machine-readable key, e.g. "no_units"
    message: str    # plain words for the operator

    def as_dict(self) -> dict:
        return {"level": self.level, "code": self.code, "message": self.message}


@dataclass
class MarkLine:
    id: str
    points: list[Point]   # meters; a closed polyline repeats its first point at the end
    handle: str
    tagged: bool


@dataclass
class Shape:
    """An obstacle or landmark entity, in meters."""
    id: str
    layer: str
    kind: str              # "polygon" (closed ring), "polyline" (open) or "circle"
    points: list[Point]    # ring without the repeated first point, or the open path
    height_m: float
    handle: str
    center: Point | None = None   # circles only
    radius: float = 0.0


@dataclass
class Dock:
    x: float
    y: float
    heading_deg: float


@dataclass
class RefMark:
    id: str
    x: float
    y: float


@dataclass
class ParsedPlan:
    path: str
    dxf_version: str = ""
    units: str = ""
    scale: float = 1.0
    layers: set[str] = field(default_factory=set)
    lines: list[MarkLine] = field(default_factory=list)
    shapes: list[Shape] = field(default_factory=list)
    boundary: list[Point] | None = None
    dock: Dock | None = None
    ref_marks: list[RefMark] = field(default_factory=list)
    issues: list[Issue] = field(default_factory=list)

    def error(self, code: str, msg: str) -> None:
        self.issues.append(Issue("error", code, msg))

    def warn(self, code: str, msg: str) -> None:
        self.issues.append(Issue("warning", code, msg))

    @property
    def errors(self) -> list[Issue]:
        return [i for i in self.issues if i.level == "error"]

    @property
    def warnings(self) -> list[Issue]:
        return [i for i in self.issues if i.level == "warning"]


# ---------- small entity helpers ----------

def _tag(entity) -> str | None:
    """The LINEMARK XDATA string, or None. The last string item is the tag, as in floorplan_server.py."""
    try:
        if not entity.has_xdata(TAG_APP):
            return None
        strings = [v for code, v in entity.get_xdata(TAG_APP) if code == 1000]
        return str(strings[-1]).strip() if strings else None
    except (ezdxf.DXFValueError, AttributeError):
        return None


def _height(entity, layer: str, scale: float) -> float:
    try:
        if entity.has_xdata(HEIGHT_APP):
            for code, v in entity.get_xdata(HEIGHT_APP):
                if code in (1040, 1041, 1070, 1071, 1000):
                    return float(v) * scale
    except (ezdxf.DXFValueError, ValueError, AttributeError):
        pass
    return DEFAULT_HEIGHT_M[layer]


def _poly_vertices(entity) -> tuple[list[tuple[float, float, float]], bool]:
    """(x, y, bulge) per vertex and the closed flag, for LWPOLYLINE and 2D POLYLINE."""
    if entity.dxftype() == "LWPOLYLINE":
        return [(x, y, b) for x, y, b in entity.get_points("xyb")], bool(entity.closed)
    verts = [(v.dxf.location.x, v.dxf.location.y, v.dxf.get("bulge", 0.0)) for v in entity.vertices]
    return verts, bool(entity.is_closed)


def _scaled(pts, scale: float) -> list[Point]:
    return [(float(x) * scale, float(y) * scale) for x, y in pts]


def _drop_repeats(pts: list[Point]) -> list[Point]:
    out: list[Point] = []
    for p in pts:
        if not out or math.dist(out[-1], p) > 1e-9:
            out.append(p)
    return out


def _iter_entities(msp):
    """Model-space entities, with block references expanded (a block's layer-0 parts take the
    INSERT's layer, as AutoCAD shows them)."""
    for e in msp:
        if e.dxftype() == "INSERT":
            try:
                for sub in e.virtual_entities():
                    if sub.dxf.layer == "0":
                        sub.dxf.layer = e.dxf.layer
                    yield sub
            except Exception:  # noqa: BLE001 - a broken block must not stop the whole read
                yield e
        else:
            yield e


# ---------- per-layer readers ----------

def _read_marking(plan: ParsedPlan, e, skipped: dict) -> None:
    kind = e.dxftype()
    if kind == "LINE":
        pts = [(e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)]
    elif kind in ("LWPOLYLINE", "POLYLINE") and not (kind == "POLYLINE" and not e.is_2d_polyline):
        verts, closed = _poly_vertices(e)
        if any(abs(b) > 1e-9 for _, _, b in verts[:len(verts) if closed else -1]):
            plan.warn("arc_segment", f"A polyline on {LAYER_MARKING} (handle {e.dxf.handle}, "
                      f"tag {_tag(e) or 'none'}) has arc segments. Only straight segments can be "
                      "marked, so it was skipped. Replace the arcs with straight segments.")
            return
        pts = [(x, y) for x, y, _ in verts]
        if closed and pts:
            pts.append(pts[0])
    else:
        skipped[(LAYER_MARKING, kind)] = skipped.get((LAYER_MARKING, kind), 0) + 1
        return
    pts = _drop_repeats(_scaled(pts, plan.scale))
    tag = _tag(e)
    plan.lines.append(MarkLine(id=tag or "", points=pts, handle=e.dxf.handle, tagged=bool(tag)))


def _read_obstacle(plan: ParsedPlan, e, layer: str, skipped: dict) -> None:
    kind = e.dxftype()
    s = plan.scale
    common = dict(id=_tag(e) or "", layer=layer, height_m=_height(e, layer, s), handle=e.dxf.handle)
    if kind == "LINE":
        pts = _scaled([(e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)], s)
        plan.shapes.append(Shape(kind="polyline", points=pts, **common))
    elif kind in ("LWPOLYLINE", "POLYLINE") and not (kind == "POLYLINE" and not e.is_2d_polyline):
        verts, closed = _poly_vertices(e)
        if any(abs(b) > 1e-9 for _, _, b in verts):
            # obstacles may have rounded parts: flatten them to short straight pieces
            p = ezpath.make_path(e)
            pts = [(v.x, v.y) for v in p.flattening(FLATTEN_TOL_M / s)]
        else:
            pts = [(x, y) for x, y, _ in verts]
        pts = _drop_repeats(_scaled(pts, s))
        if len(pts) > 2 and math.dist(pts[0], pts[-1]) < 1e-9:
            pts, closed = pts[:-1], True
        if len(pts) < 2:
            return
        plan.shapes.append(Shape(kind="polygon" if closed and len(pts) > 2 else "polyline",
                                 points=pts, **common))
    elif kind == "CIRCLE":
        cx, cy, r = e.dxf.center.x * s, e.dxf.center.y * s, e.dxf.radius * s
        plan.shapes.append(Shape(kind="circle", points=circle_polygon(cx, cy, r), center=(cx, cy),
                                 radius=r, **common))
    elif kind in ("TEXT", "MTEXT", "HATCH", "DIMENSION", "POINT"):
        return  # annotation on an obstacle layer is harmless
    else:
        skipped[(layer, kind)] = skipped.get((layer, kind), 0) + 1


def _read_start(plan: ParsedPlan, entities: list) -> None:
    circles = [e for e in entities if e.dxftype() == "CIRCLE"]
    heads = [e for e in entities if e.dxftype() == "LINE"]
    if not circles:
        plan.error("no_dock", f"No dock pose: draw a CIRCLE on layer {LAYER_START} at the robot's "
                   "start position, and a LINE from its center for the heading.")
        return
    if len(circles) > 1:
        plan.warn("many_docks", f"{len(circles)} circles on {LAYER_START}; the first one is the dock.")
    s = plan.scale
    cx, cy = circles[0].dxf.center.x * s, circles[0].dxf.center.y * s
    heading = 0.0
    if heads:
        a = (heads[0].dxf.start.x * s, heads[0].dxf.start.y * s)
        b = (heads[0].dxf.end.x * s, heads[0].dxf.end.y * s)
        if math.dist(a, (cx, cy)) > math.dist(b, (cx, cy)):
            a, b = b, a  # the heading points away from the circle
        heading = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    else:
        plan.warn("no_heading", f"No heading LINE on {LAYER_START}; the dock heading is taken as 0 deg (+x).")
    plan.dock = Dock(cx, cy, heading)


def _read_boundary(plan: ParsedPlan, entities: list) -> None:
    rings = []
    for e in entities:
        if e.dxftype() in ("LWPOLYLINE", "POLYLINE"):
            verts, closed = _poly_vertices(e)
            pts = _drop_repeats(_scaled([(x, y) for x, y, _ in verts], plan.scale))
            if len(pts) > 2 and math.dist(pts[0], pts[-1]) < 1e-9:
                pts, closed = pts[:-1], True
            if closed and len(pts) >= 3:
                rings.append(pts)
                continue
        plan.warn("bad_boundary", f"{e.dxftype()} (handle {e.dxf.handle}) on {LAYER_BOUNDARY} is not a "
                  "closed polyline and was ignored.")
    if not rings:
        return
    if len(rings) > 1:
        plan.warn("many_boundaries", f"{len(rings)} closed outlines on {LAYER_BOUNDARY}; the largest is used.")
    plan.boundary = max(rings, key=_ring_area)


def _ring_area(ring: list[Point]) -> float:
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))) / 2


def _read_refs(plan: ParsedPlan, entities: list) -> None:
    s = plan.scale
    for e in entities:
        if e.dxftype() == "POINT":
            x, y = e.dxf.location.x, e.dxf.location.y
        elif e.dxftype() == "CIRCLE":
            x, y = e.dxf.center.x, e.dxf.center.y
        else:
            continue  # crosses and labels drawn around a mark are decoration
        plan.ref_marks.append(RefMark(_tag(e) or f"R{len(plan.ref_marks) + 1}", x * s, y * s))


# ---------- ids ----------

def _number_lines(plan: ParsedPlan) -> None:
    taken = {ln.id for ln in plan.lines if ln.tagged}
    n = 0
    for ln in plan.lines:
        if ln.tagged:
            continue
        n += 1
        while f"L{n}" in taken:
            n += 1
        ln.id = f"L{n}"
        taken.add(ln.id)
        plan.warn("untagged_line", f"A line on {LAYER_MARKING} (handle {ln.handle}) has no {TAG_APP} "
                  f"tag; it was numbered {ln.id} in drawing order.")


def _name_shapes(plan: ParsedPlan) -> None:
    """Obstacle ids need not come from the drawing, but must be unique in mission.json."""
    seen: dict[str, int] = {}
    counters: dict[str, int] = {}
    for sh in plan.shapes:
        if not sh.id:
            counters[sh.layer] = counters.get(sh.layer, 0) + 1
            sh.id = f"{sh.layer}_{counters[sh.layer]}"
        base = sh.id
        seen[base] = seen.get(base, 0) + 1
        if seen[base] > 1:
            sh.id = f"{base}#{seen[base]}"


# ---------- entry point ----------

def read_dxf(path: str) -> ParsedPlan:
    """Read the drawing. Problems go into plan.issues; this function does not raise for bad input."""
    plan = ParsedPlan(path=path)
    try:
        doc = ezdxf.readfile(path)
    except IOError as exc:
        plan.error("unreadable", f"Cannot open the file: {exc}")
        return plan
    except ezdxf.DXFStructureError as exc:
        plan.error("not_dxf", f"The file is not a valid DXF drawing ({exc}). In AutoCAD use "
                   "Save As > AutoCAD 2000 DXF or later.")
        return plan

    plan.dxf_version = doc.dxfversion
    if doc.dxfversion < MIN_DXF_VERSION:
        plan.error("old_dxf", f"The DXF version is {doc.acad_release} ({doc.dxfversion}); "
                   "save it as AutoCAD 2000 DXF or later.")
    code = doc.header.get("$INSUNITS", 0)
    if code not in UNITS:
        if code in (0, None):
            plan.error("no_units", "The drawing has no units ($INSUNITS is unset). In AutoCAD run "
                       "UNITS and set Insertion scale to Meters, Centimeters or Millimeters.")
        else:
            plan.error("bad_units", f"The drawing units ($INSUNITS = {code}) are not supported; "
                       "use meters, centimeters or millimeters.")
        return plan
    plan.units, plan.scale = UNITS[code]

    plan.layers = {layer.dxf.name.upper() for layer in doc.layers}
    msp = doc.modelspace()
    skipped: dict[tuple[str, str], int] = {}
    by_layer: dict[str, list] = {}
    for e in _iter_entities(msp):
        layer = e.dxf.layer.upper()
        if layer in ROBOT_LAYERS:
            by_layer.setdefault(layer, []).append(e)
            plan.layers.add(layer)

    for e in by_layer.get(LAYER_MARKING, []):
        _read_marking(plan, e, skipped)
    for layer in OBSTACLE_LAYERS:
        for e in by_layer.get(layer, []):
            _read_obstacle(plan, e, layer, skipped)
    _read_start(plan, by_layer.get(LAYER_START, []))
    _read_boundary(plan, by_layer.get(LAYER_BOUNDARY, []))
    _read_refs(plan, by_layer.get(LAYER_REFS, []))

    for (layer, kind), n in sorted(skipped.items()):
        what = "lines to mark" if layer == LAYER_MARKING else "obstacles"
        plan.warn("unsupported_entity", f"{n} {kind} entit{'y' if n == 1 else 'ies'} on {layer} "
                  f"{'is' if n == 1 else 'are'} not supported as {what} and "
                  f"{'was' if n == 1 else 'were'} ignored. Use LINE or LWPOLYLINE with straight segments.")
    _number_lines(plan)
    _name_shapes(plan)
    return plan
