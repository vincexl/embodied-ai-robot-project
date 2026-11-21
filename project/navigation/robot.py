"""Robot geometry used by the planner, the follower and the localizer.

Claude-written (2026-11-20). Offsets are from base_link (the midpoint between the
wheels), +x forward, +y left, metres. W2 measures the pen tip, the camera and the
footprint from the Onshape model into project/sim/robot/cad_offsets.yaml; until
that file exists the placeholders from the team brief are used. The yaml reader
is deliberately tolerant about layout: it looks for keys named pen_tip, camera_down
(or camera), laser (or lidar) and footprint anywhere in the file.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

PROJECT_DIR = Path(__file__).resolve().parents[1]
CAD_OFFSETS = PROJECT_DIR / "sim" / "robot" / "cad_offsets.yaml"

# Placeholder footprint (rectangle around the chassis). Not in the brief: chosen to
# enclose the lidar cap (front, about 0.09 m) and the camera mount (rear, -0.12 m)
# with a little room. Replace from cad_offsets.yaml.
PLACEHOLDER_FOOTPRINT = [(0.10, 0.095), (-0.16, 0.095), (-0.16, -0.095), (0.10, -0.095)]


@dataclass
class RobotGeometry:
    wheel_diameter: float = 0.0659
    track: float = 0.1338
    pen: tuple[float, float] = (-0.08, 0.0)
    camera: tuple[float, float] = (-0.12, 0.0)
    laser: tuple[float, float, float] = (0.061, 0.0, 0.0)   # x, y, yaw
    footprint: list[tuple[float, float]] = field(default_factory=lambda: list(PLACEHOLDER_FOOTPRINT))
    source: str = "brief placeholders"

    @property
    def radius(self) -> float:
        """Circumscribed radius of the footprint about base_link (turns in place sweep it)."""
        return max(math.hypot(x, y) for x, y in self.footprint)

    @property
    def half_width(self) -> float:
        return max(abs(y) for _, y in self.footprint)

    @property
    def pen_back(self) -> float:
        """How far the pen tip is behind base_link (positive when behind)."""
        return -self.pen[0]


def _find(d: Any, names: tuple[str, ...]) -> Any:
    """Depth-first search for the first key in names."""
    if isinstance(d, dict):
        for k, v in d.items():
            if str(k).lower() in names:
                return v
        for v in d.values():
            found = _find(v, names)
            if found is not None:
                return found
    return None


def _xy(v: Any) -> tuple[float, float] | None:
    if isinstance(v, dict) and "x" in v:
        return float(v["x"]), float(v.get("y", 0.0))
    if isinstance(v, (list, tuple)) and len(v) >= 2:
        return float(v[0]), float(v[1])
    return None


def load_geometry(path: str | Path | None = None) -> RobotGeometry:
    """Geometry from cad_offsets.yaml if it exists, else the placeholders."""
    p = Path(path) if path else CAD_OFFSETS
    geo = RobotGeometry()
    if not p.exists():
        return geo
    data = yaml.safe_load(p.read_text()) or {}
    pen = _xy(_find(data, ("pen_tip", "pen")))
    cam = _xy(_find(data, ("camera_down", "camera")))
    las = _find(data, ("laser", "lidar"))
    fp = _find(data, ("footprint",))
    if pen:
        geo.pen = pen
    if cam:
        geo.camera = cam
    las_xy = _xy(las)
    if las_xy:
        yaw = float(las.get("yaw", 0.0)) if isinstance(las, dict) else 0.0
        geo.laser = (las_xy[0], las_xy[1], yaw)
    if isinstance(fp, list) and len(fp) >= 3:
        geo.footprint = [(float(a), float(b)) for a, b in fp]
    elif isinstance(fp, dict) and {"x_min", "x_max", "y_min", "y_max"} <= set(fp):
        geo.footprint = [(fp["x_max"], fp["y_max"]), (fp["x_min"], fp["y_max"]),
                         (fp["x_min"], fp["y_min"]), (fp["x_max"], fp["y_min"])]
    geo.source = str(p)
    return geo
