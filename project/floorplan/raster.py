"""Occupancy grid from a parsed plan: map.pgm + map.yaml for map_server, RViz and the localizer.

Claude-written (2026-11-20), workstream W1. FP-6(a), FP-7.

Grid: 1 cm cells. The origin (lower-left corner of the lower-left cell) is snapped to a whole
number of cells, so cell edges fall on round drawing coordinates and map frame = drawing
frame with no shift. Cell (row, col) covers
    x in [ox + col*res, ox + (col+1)*res),  y in [oy + (h-1-row)*res, oy + (h-row)*res)
(row 0 is the top of the image, as PGM stores it).

Values: 0 occupied (walls, equipment, columns), 254 free (inside the drawing area),
205 unknown (outside it), the usual map_server trinary convention.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from PIL import Image

from .geometry import Point, Segment, bbox

RES_M = 0.01
MARGIN_M = 0.25
FREE, UNKNOWN, OCCUPIED = 254, 205, 0


class Grid:
    def __init__(self, ring: list[Point], res: float = RES_M, margin: float = MARGIN_M):
        x0, y0, x1, y1 = bbox(ring)
        self.res = res
        # round() first so 0.25 / 0.01 does not floor to 24.999...
        self.ox = round(math.floor(round((x0 - margin) / res, 6)) * res, 6)
        self.oy = round(math.floor(round((y0 - margin) / res, 6)) * res, 6)
        self.w = int(math.ceil(round((x1 + margin - self.ox) / res, 6)))
        self.h = int(math.ceil(round((y1 + margin - self.oy) / res, 6)))
        self.data = np.full((self.h, self.w), UNKNOWN, dtype=np.uint8)

    def cell(self, x: float, y: float) -> tuple[int, int]:
        """(row, col) of the cell that contains drawing point (x, y)."""
        col = math.floor(round((x - self.ox) / self.res, 9))
        row = self.h - 1 - math.floor(round((y - self.oy) / self.res, 9))
        return row, col

    def fill_polygon(self, poly: list[Point], value: int) -> None:
        """Set every cell whose center is inside poly (even-odd rule)."""
        x0, y0, x1, y1 = bbox(poly)
        r1, c0 = self.cell(x0, y0)
        r0, c1 = self.cell(x1, y1)
        r0, c0 = max(r0, 0), max(c0, 0)
        r1, c1 = min(r1, self.h - 1), min(c1, self.w - 1)
        if r0 > r1 or c0 > c1:
            return
        cols = np.arange(c0, c1 + 1)
        rows = np.arange(r0, r1 + 1)
        xs = self.ox + (cols + 0.5) * self.res
        ys = self.oy + (self.h - 1 - rows + 0.5) * self.res
        X, Y = np.meshgrid(xs, ys)
        inside = np.zeros(X.shape, dtype=bool)
        n = len(poly)
        for i in range(n):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
            if ay == by:
                continue
            crosses = (ay > Y) != (by > Y)
            xint = ax + (Y - ay) * (bx - ax) / (by - ay)
            inside ^= crosses & (X < xint)
        self.data[r0:r1 + 1, c0:c1 + 1][inside] = value

    def draw_segment(self, seg: Segment, value: int, thickness: float = 0.0) -> None:
        """Mark every cell the segment passes through (sampled at a quarter cell, so the chain of
        cells is 4-connected and scans cannot slip through), widened by `thickness` if given.
        The default 0 keeps a box's outline from growing past the drawn edge."""
        (ax, ay), (bx, by) = seg
        length = math.dist(seg[0], seg[1])
        n = max(1, math.ceil(length / (self.res / 4)))
        nx, ny = (-(by - ay) / length, (bx - ax) / length) if length > 1e-12 else (0.0, 0.0)
        offsets = [0.0] if thickness <= 0 else \
            np.linspace(-thickness / 2, thickness / 2, math.ceil(thickness / (self.res / 2)) + 1)
        t = np.linspace(0.0, 1.0, n + 1)
        for off in offsets:
            xs = ax + (bx - ax) * t + nx * off
            ys = ay + (by - ay) * t + ny * off
            cols = np.floor(np.round((xs - self.ox) / self.res, 9)).astype(int)
            rows = self.h - 1 - np.floor(np.round((ys - self.oy) / self.res, 9)).astype(int)
            ok = (rows >= 0) & (rows < self.h) & (cols >= 0) & (cols < self.w)
            self.data[rows[ok], cols[ok]] = value

    def save(self, out_dir: Path, stem: str = "map") -> list[str]:
        Image.fromarray(self.data).save(out_dir / f"{stem}.pgm")
        (out_dir / f"{stem}.yaml").write_text(
            f"image: {stem}.pgm\n"
            "mode: trinary\n"
            f"resolution: {self.res}\n"
            f"origin: [{self.ox}, {self.oy}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n", encoding="utf-8")
        return [f"{stem}.pgm", f"{stem}.yaml"]


def build_grid(ring: list[Point], closed_shapes: list[list[Point]], segments: list[Segment]) -> Grid:
    g = Grid(ring)
    g.fill_polygon(ring, FREE)
    for poly in closed_shapes:
        g.fill_polygon(poly, OCCUPIED)
    for seg in segments:
        g.draw_segment(seg, OCCUPIED)
    return g
