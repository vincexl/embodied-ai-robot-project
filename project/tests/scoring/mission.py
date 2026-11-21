"""mission.json checks against the section 6.3 contract (used by scenario S1).

Claude-written, 2026-11-20.
"""
from __future__ import annotations

import math

REQUIRED = ("plan", "sha256", "units", "bounds", "dock", "lines", "obstacles", "landmarks", "warnings")


def validate_mission(m: dict) -> list[str]:
    """Problems with a mission, in plain words. An empty list means it follows the contract."""
    p = [f"missing key '{k}'" for k in REQUIRED if k not in m]
    if p:
        return p
    if m["units"] != "m":
        p.append(f"units must be 'm', got {m['units']!r}")
    try:
        (x0, y0), (x1, y1) = m["bounds"]
        if not (x1 > x0 and y1 > y0):
            p.append("bounds are empty or reversed")
    except (TypeError, ValueError):
        p.append("bounds must be [[xmin, ymin], [xmax, ymax]]")
        x0 = y0 = -math.inf
        x1 = y1 = math.inf
    for k in ("x", "y", "heading_deg"):
        if k not in m["dock"]:
            p.append(f"dock has no '{k}'")
    if not m["lines"]:
        p.append("no lines to mark")
    ids = [ln.get("id") for ln in m["lines"]]
    if len(set(ids)) != len(ids):
        p.append("duplicate line ids")
    for ln in m["lines"]:
        pts = ln.get("points", [])
        if len(pts) < 2:
            p.append(f"line {ln.get('id')} has fewer than two points")
            continue
        length = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        if length < 0.05:
            p.append(f"line {ln['id']} is shorter than 5 cm")
        if "length_m" in ln and abs(ln["length_m"] - length) > 1e-3:
            p.append(f"line {ln['id']} length_m {ln['length_m']} does not match its points ({length:.4f})")
        for x, y in pts:
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                p.append(f"line {ln['id']} point ({x}, {y}) is outside the bounds")
    for ob in m["obstacles"]:
        # W1's converter writes a wall as a 2-point segment (floorplan/README.md, inside the
        # section 6.3 schema); every other obstacle is an outline. W7 integration, 2026-11-21.
        wall = ob.get("layer") == "WALLS" and len(ob.get("polygon", [])) == 2
        if len(ob.get("polygon", [])) < 3 and not wall:
            p.append(f"obstacle {ob.get('id')} polygon has fewer than three corners")
    return p
