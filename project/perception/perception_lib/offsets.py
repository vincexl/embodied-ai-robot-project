"""Robot body offsets (lidar, pen tip, downward camera, footprint).

Claude-written (2026-11-20; CAD values 2026-11-21). W2 measured the offsets
from the Onshape model in project/sim/robot/cad_offsets.yaml; this reader uses
that file and falls back to the same CAD numbers if it is missing. The reader accepts a few spellings, because the
file's exact layout is W2's choice; the expected layout is:

    lidar:       {x: 0.0731, y: 0.0, z: 0.094, yaw: 0.0}
    pen_tip:     {x: 0.1635, y: 0.0}
    camera_down: {x: 0.0396, y: 0.0, z: 0.0143, height_above_floor: 0.0472,
                  horizontal_fov: 1.05, width: 320, height: 240}
    footprint:   [[x, y], ...] outline (its bounding box is used) or {x_min, ...}

All values in meters and radians, measured from base_link (the axle center).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import yaml

# Fallback when the yaml is missing: W2's CAD values of 2026-11-20
# (project/sim/robot/cad_offsets.yaml), footprint = bounding box of its outline.
DEFAULTS = {
    "lidar": {"x": 0.0731, "y": 0.0, "z": 0.094, "yaw": 0.0},
    "pen_tip": {"x": 0.1635, "y": 0.0},
    "camera_down": {"x": 0.0396, "y": 0.0, "z": 0.0143, "yaw": 0.0},
    "footprint": {"x_min": -0.0814, "x_max": 0.1794, "y_min": -0.0774, "y_max": 0.0774},
}
WHEEL_RADIUS = 0.03295
CAMERA_DEFAULTS = {"height_above_floor": 0.0143 + WHEEL_RADIUS, "horizontal_fov": 1.05,
                   "width": 320, "height": 240}

ALIASES = {
    "lidar": ("lidar", "laser", "lidar_link", "laser_link", "rplidar"),
    "pen_tip": ("pen_tip", "pen"),
    "camera_down": ("camera_down", "down_camera", "camera"),
    "footprint": ("footprint",),
}

# perception_lib -> perception -> project
PROJECT_DIR = Path(__file__).resolve().parents[2]
DEFAULT_CAD_YAML = PROJECT_DIR / "sim" / "robot" / "cad_offsets.yaml"


@dataclass
class Offset:
    x: float
    y: float
    z: float = 0.0
    yaw: float = 0.0


@dataclass
class Footprint:
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    @property
    def half_width(self) -> float:
        return max(abs(self.y_min), abs(self.y_max))


@dataclass
class RobotOffsets:
    lidar: Offset
    pen_tip: Offset
    camera_down: Offset
    footprint: Footprint
    source: str
    camera: dict            # height_above_floor (m), horizontal_fov (rad), width, height (px)


def _as_offset(raw, default: dict) -> Offset:
    """Accept {x, y, z, yaw}, {xyz: [..], rpy: [..]} or a plain [x, y, z] list."""
    merged = dict(default)
    if isinstance(raw, dict):
        if "xyz" in raw:
            xyz = list(raw["xyz"]) + [0.0] * 3
            merged.update(x=xyz[0], y=xyz[1], z=xyz[2])
        if "rpy" in raw:
            merged["yaw"] = list(raw["rpy"])[2]
        for key in ("x", "y", "z", "yaw"):
            if key in raw:
                merged[key] = raw[key]
    elif isinstance(raw, (list, tuple)):
        vals = list(raw) + [0.0] * 3
        merged.update(x=vals[0], y=vals[1], z=vals[2])
    return Offset(float(merged["x"]), float(merged["y"]),
                  float(merged.get("z", 0.0)), float(merged.get("yaw", 0.0)))


def _as_footprint(raw, default: dict) -> Footprint:
    """Accept {x_min..y_max}, {length, width, x_offset} or a polygon list."""
    d = dict(default)
    if isinstance(raw, dict):
        if "length" in raw and "width" in raw:
            cx = float(raw.get("x_offset", raw.get("center_x", 0.0)))
            d = {"x_min": cx - raw["length"] / 2, "x_max": cx + raw["length"] / 2,
                 "y_min": -raw["width"] / 2, "y_max": raw["width"] / 2}
        else:
            d.update({k: raw[k] for k in ("x_min", "x_max", "y_min", "y_max") if k in raw})
        if "polygon" in raw:
            raw = raw["polygon"]
    if isinstance(raw, list) and raw and isinstance(raw[0], (list, tuple)):
        xs = [float(p[0]) for p in raw]
        ys = [float(p[1]) for p in raw]
        d = {"x_min": min(xs), "x_max": max(xs), "y_min": min(ys), "y_max": max(ys)}
    return Footprint(*(float(d[k]) for k in ("x_min", "x_max", "y_min", "y_max")))


def _find(data: dict, names: tuple[str, ...]):
    """Look for any alias at the top level or one level down (e.g. under 'offsets')."""
    for name in names:
        if name in data:
            return data[name]
    for value in data.values():
        if isinstance(value, dict):
            for name in names:
                if name in value:
                    return value[name]
    return None


def load_offsets(path: str | Path | None = None) -> RobotOffsets:
    """Read cad_offsets.yaml if it exists, else use the built-in CAD fallback."""
    p = Path(path) if path else DEFAULT_CAD_YAML
    data: dict = {}
    source = "built-in CAD fallback (cad_offsets.yaml not found)"
    if p.is_file():
        loaded = yaml.safe_load(p.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            data, source = loaded, str(p)
    return RobotOffsets(
        lidar=_as_offset(_find(data, ALIASES["lidar"]), DEFAULTS["lidar"]),
        pen_tip=_as_offset(_find(data, ALIASES["pen_tip"]), DEFAULTS["pen_tip"]),
        camera_down=_as_offset(_find(data, ALIASES["camera_down"]), DEFAULTS["camera_down"]),
        footprint=_as_footprint(_find(data, ALIASES["footprint"]), DEFAULTS["footprint"]),
        source=source,
        camera=_camera_info(_find(data, ALIASES["camera_down"])),
    )


def _camera_info(raw) -> dict:
    """Height above the floor, field of view and image size of the downward camera."""
    info = dict(CAMERA_DEFAULTS)
    if isinstance(raw, dict):
        for key in info:
            if key in raw:
                info[key] = type(CAMERA_DEFAULTS[key])(raw[key])
        if "height_above_floor" not in raw and "z" in raw:
            info["height_above_floor"] = float(raw["z"]) + WHEEL_RADIUS
    return info
