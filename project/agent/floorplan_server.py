"""Floorplan MCP server: lets the agent read planned floor-marking lines from a DXF drawing.

Runs as a separate process; the agent starts it over stdio via MultiServerMCPClient.
Frame convention: the map frame equals the drawing frame (meters, origin at the inner
SW corner of the hall, x east, y north).
"""
import math
import os

import ezdxf
from mcp.server.fastmcp import FastMCP

# Constants
DXF_PATH = os.environ.get("FLOORPLAN_DXF", "/workspace/maps/factory_floor/factory_floor.dxf")
LAYER = "PLANNED_MARKING"      # the contract: planned lines live on this (purple) layer
TAG_APP = "LINEMARK"           # XDATA app name that holds each line's id (L1, L2, ...)
UNIT_TO_M = {0: 1.0, 1: 0.0254, 2: 0.3048, 4: 0.001, 5: 0.01, 6: 1.0}  # DXF $INSUNITS -> meters

# Initialize the FastMCP server that allows agents to interact with the floorplan in dxf format
mcp = FastMCP("floorplan")


# Helpers

def _to_map(x: float, y: float) -> list[float]:
    """Drawing frame -> map frame. Identity for now; change here if the map origin moves."""
    return [round(float(x), 3), round(float(y), 3)]   # float(): ezdxf may return numpy floats, which JSON rejects


def _line_id(entity) -> str:
    """Read the LINEMARK tag; fall back to the DXF handle so every line still has an id."""
    if entity.has_xdata(TAG_APP):
        return entity.get_xdata(TAG_APP)[-1][1]   # last XDATA item is the tag string
    return f"handle:{entity.dxf.handle}"


def _load_lines() -> tuple[list[dict], list[str]]:
    """Read every entity on the PLANNED_MARKING layer. Returns (lines, warnings)."""
    doc = ezdxf.readfile(DXF_PATH)
    msp = doc.modelspace()
    warnings = []

    units = doc.header.get("$INSUNITS", 0)
    scale = UNIT_TO_M.get(units)
    if scale is None:
        warnings.append(f"unknown $INSUNITS={units}; assuming meters")
        scale = 1.0

    lines = []
    for e in msp.query(f'*[layer=="{LAYER}"]'):
        if e.dxftype() == "LINE":
            raw = [(e.dxf.start.x, e.dxf.start.y), (e.dxf.end.x, e.dxf.end.y)]
            closed = False
        elif e.dxftype() == "LWPOLYLINE":
            raw = [(x, y) for x, y in e.get_points("xy")]
            closed = bool(e.closed)
        else:
            warnings.append(f"skipped {e.dxftype()} (handle {e.dxf.handle}) on {LAYER}")
            continue
        points = [_to_map(x * scale, y * scale) for x, y in raw]
        lines.append({"id": _line_id(e), "type": e.dxftype(), "points": points, "closed": closed})

    ids = [ln["id"] for ln in lines]
    for dup in sorted({i for i in ids if ids.count(i) > 1}):
        warnings.append(f"duplicate line id {dup}")

    # the DWG is the master; a DXF older than it may be missing edits
    dwg = os.path.splitext(DXF_PATH)[0] + ".dwg"
    if os.path.exists(dwg) and os.path.getmtime(dwg) > os.path.getmtime(DXF_PATH) + 60:
        warnings.append("DXF is older than the DWG; re-export it to include recent edits")

    return lines, warnings


def _length(points: list[list[float]], closed: bool) -> float:
    path = points + [points[0]] if closed else points
    return round(sum(math.dist(a, b) for a, b in zip(path, path[1:])), 3)


# Add tools

@mcp.tool()
def get_planned_lines() -> dict:
    """List every planned floor-marking line (the purple PLANNED_MARKING layer) with its id,
    start point, end point and length, in the map frame (meters, origin at the inner SW corner).
    Call this to know which planned lines exist in the floorplan before navigating or marking them.
    """
    try:
        lines, warnings = _load_lines()
    except (IOError, ezdxf.DXFStructureError) as exc:
        # return the problem instead of raising, so the agent can report it
        return {"error": f"cannot read floorplan {DXF_PATH}: {exc}"}

    result = []
    for ln in lines:
        pts = ln["points"]
        result.append({
            "id": ln["id"],
            "type": "closed_polyline" if ln["closed"] else ln["type"].lower(),
            "start": pts[0],
            "end": pts[0] if ln["closed"] else pts[-1],   # a closed box ends where it starts
            "length_m": _length(pts, ln["closed"]),
            "points": pts,
        })
    return {"frame": "map", "units": "m", "count": len(result), "lines": result, "warnings": warnings}


@mcp.tool()
def check_work_zone(x: float, y: float, line_id: str|None = None, exclude_ids: list[str] | None = None, zone_radius_m: float = 10.0, arrive_radius_m: float = 0.5) -> dict:
    """Report how far the robot is from the start point of a planned line.
    (x, y) is the robot's position in the map frame, in meters.
    
    With line_id (the line the operator assigned): distance and state for that line.
    Without line_id: the nearest line, plus any other lines whose start is inside the
    zone radius in also_in_zone, so close-together starts are visible.
    
    state is 'outside' (farther than zone_radius_m), 'in_zone' (within zone_radius_m)
    or 'arrived' (within arrive_radius_m).
    
    Marking may start only when the assigned line_id reports 'arrived'; then ask the
    operator to confirm the position before marking.
    
    Returns: line_id, mode ('assigned' or 'nearest'), start [x, y], distance_m, state,
    also_in_zone [{id, distance_m}], warnings. On bad input: error (+ known_ids).

    Pass exclude_ids with the ids of lines already painted. A state of "outside" with an
    empty also_in_zone means no unpainted lines remains in this zone; the result is then the
    nearest remaining line anywhere on the drawing.
    """

    if arrive_radius_m <= 0 or arrive_radius_m >= zone_radius_m:
        return {"error": "need 0 < arrive_radius_m < zone_radius_m",
                "arrive_radius_m": arrive_radius_m, "zone_radius_m": zone_radius_m}
    try:
        all_lines, warnings = _load_lines()
    except (IOError, ezdxf.DXFStructureError) as exc:
        return {"error": f"cannot read floorplan {DXF_PATH}: {exc}"}

    # Compute distance to each line's start point and find the nearest one
    candidates = [
        ln for ln in all_lines if ln['id'] == line_id
    ] if line_id is not None else all_lines

    if exclude_ids:
        candidates = [ln for ln in candidates if ln["id"] not in exclude_ids]
        if not candidates:
            return {
                "error": "no remaining lines", "excluded": exclude_ids,
                "warnings": warnings
            }

    if not candidates:
        return {
            "error" : f"unknown line_id: {line_id}",
            "known_ids": [ln['id'] for ln in all_lines],
            "warnings": warnings}


    # Distance from the robot to each candidate's start point, nearest first
    ranked = sorted(
        ((math.dist((x, y), ln['points'][0]), ln) for ln in candidates),
        key = lambda pair: pair[0]
    )

    distance, target = ranked[0]

    if distance <= arrive_radius_m:
        state = "arrived"
    elif distance <= zone_radius_m:
        state = "in_zone"
    else:
        state = "outside"

    also_in_zone = []
    if line_id is None:
        also_in_zone = [
            {'id': ln['id'], 'distance_m': round(d, 3)}
            for d, ln in ranked[1:] if d <= zone_radius_m
        ]

    return {
        "line_id": target['id'],
        "mode": "assigned" if line_id is not None else "nearest",
        "start": target['points'][0],
        "distance_m": round(distance, 3),
        "state": state,
        "also_in_zone": also_in_zone,
        "warnings": warnings,
        }


if __name__ == "__main__":
    mcp.run(transport="stdio")   # talks to its client over stdin/stdout; looks idle when run alone
