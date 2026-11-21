"""Shared pytest fixtures: build small DXF drawings with ezdxf.

Claude-written (2026-11-20), workstream W1. Run from /workspace/project:
    python3 -m pytest floorplan/tests -q
"""
from __future__ import annotations

import sys
from pathlib import Path

import ezdxf
import pytest

PROJECT = Path(__file__).resolve().parents[2]
REPO = PROJECT.parent
if str(PROJECT) not in sys.path:
    sys.path.insert(0, str(PROJECT))

LAYERS = ("PLANNED_MARKING", "WALLS", "EQUIPMENT", "COLUMNS", "ROBOT_START", "BOUNDARY", "REFERENCE_MARKS")


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


class Drawing:
    """A tiny plan builder. Coordinates are in drawing units; scale=1000 for millimeters, etc."""

    def __init__(self, units: int | None = 6, version: str = "R2010", scale: float = 1.0,
                 layers=LAYERS):
        self.doc = ezdxf.new(version)
        self.s = scale
        if units is None:
            self.doc.header["$INSUNITS"] = 0
        else:
            self.doc.header["$INSUNITS"] = units
        if version != "R12":
            self.doc.appids.add("LINEMARK")
            self.doc.appids.add("OBJHEIGHT")
        for name in layers:
            self.doc.layers.add(name)
        self.msp = self.doc.modelspace()

    def _p(self, pts):
        return [(x * self.s, y * self.s) for x, y in pts]

    def tag(self, e, text):
        e.set_xdata("LINEMARK", [(1000, text)])
        return e

    def line(self, a, b, tag=None, layer="PLANNED_MARKING"):
        e = self.msp.add_line(*self._p([a, b]), dxfattribs={"layer": layer})
        return self.tag(e, tag) if tag else e

    def poly(self, pts, closed=False, tag=None, layer="PLANNED_MARKING", height=None):
        e = self.msp.add_lwpolyline(self._p(pts), close=closed, dxfattribs={"layer": layer})
        if height is not None:
            e.set_xdata("OBJHEIGHT", [(1040, height * self.s)])
        return self.tag(e, tag) if tag else e

    def box(self, x0, y0, x1, y1, tag=None, height=None):
        return self.poly(rect(x0, y0, x1, y1), True, tag, "EQUIPMENT", height)

    def dock(self, x, y, heading_to=None):
        self.msp.add_circle(self._p([(x, y)])[0], 0.05 * self.s, dxfattribs={"layer": "ROBOT_START"})
        if heading_to:
            self.msp.add_line(*self._p([(x, y), heading_to]), dxfattribs={"layer": "ROBOT_START"})

    def boundary(self, x0, y0, x1, y1):
        return self.poly(rect(x0, y0, x1, y1), True, None, "BOUNDARY")

    def save(self, path: Path) -> Path:
        self.doc.saveas(path)
        return path


def good_drawing(scale: float = 1.0, units: int = 6) -> Drawing:
    """A valid 2.0 x 1.5 m plan: paper outline, 4 boxes in the corners, 2 lines, a dock."""
    d = Drawing(units=units, scale=scale)
    d.boundary(0, 0, 2.0, 1.5)
    d.box(0.10, 0.10, 0.34, 0.28, "BOX1", height=0.25)
    d.box(1.66, 0.10, 1.90, 0.28, "BOX2", height=0.25)
    d.box(1.66, 1.22, 1.90, 1.40, "BOX3", height=0.25)
    d.box(0.10, 1.22, 0.34, 1.40, "BOX4", height=0.25)
    d.line((0.5, 0.6), (1.5, 0.6), "L1")
    d.line((0.5, 0.9), (1.4, 1.1), "L2")
    d.dock(0.25, 0.75, heading_to=(0.40, 0.75))
    return d


@pytest.fixture
def good_dxf(tmp_path) -> Path:
    return good_drawing().save(tmp_path / "good.dxf")
