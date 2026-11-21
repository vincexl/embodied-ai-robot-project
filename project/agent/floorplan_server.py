"""Floorplan MCP server: lets the agent read the active job's planned lines.

Originally read the DXF drawing directly (Nov 9). Claude-written changes
(2026-11-20): W1's upload service now converts the drawing into mission.json
(REQUIREMENTS 6.3), so this server reads that file through mission.py. The
output of get_planned_lines keeps its Nov 9 shape. The work-zone check moved
into car_tools.check_work_zone, which uses the live localization pose instead
of a position the model passes in (paper gap G6).

Frame convention: the map frame equals the drawing frame (FP-7), meters.
Runs as a separate process; the agent starts it over stdio with MISSION_JSON set.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from mcp.server.fastmcp import FastMCP  # noqa: E402

from mission import MissionError, load_mission  # noqa: E402

mcp = FastMCP("floorplan")


def _mission():
    return load_mission(os.environ.get("MISSION_JSON") or None)


@mcp.tool()
def get_planned_lines() -> dict:
    """List every planned line of the active job with its id, start point, end point,
    length and points, in the map (= drawing) frame, meters.
    Call this to know which lines exist before planning or marking them."""
    try:
        m = _mission()
    except MissionError as exc:
        return {"error": f"cannot read the mission: {exc}"}
    lines = []
    for ln in m.lines.values():
        pts = ln["points"]
        lines.append({"id": ln["id"], "type": "line" if len(pts) == 2 else "polyline",
                      "start": pts[0], "end": pts[-1], "length_m": ln["length_m"], "points": pts})
    return {"plan": m.name, "frame": "map", "units": "m", "count": len(lines),
            "lines": lines, "warnings": m.warnings}


@mcp.tool()
def get_mission_info() -> dict:
    """The active job's drawing: plan name, drawing checksum (sha256), bounds of the
    drawing (the robot may not leave them), dock pose, known obstacles and landmarks,
    and the converter's warnings."""
    try:
        m = _mission()
    except MissionError as exc:
        return {"error": f"cannot read the mission: {exc}"}
    return {"plan": m.name, "sha256": m.sha256, "path": str(m.path),
            "bounds": m.data["bounds"], "dock": m.dock,
            "obstacles": [{"id": o["id"], "layer": o.get("layer"), "polygon": o["polygon"]}
                          for o in m.obstacles],
            "landmarks": m.data.get("landmarks", []), "warnings": m.warnings}


if __name__ == "__main__":
    mcp.run(transport="stdio")   # talks to its client over stdin/stdout; looks idle when run alone
