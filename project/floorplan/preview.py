"""Preview image (preview.png) of a parsed plan, with line ids. FP-6(d), FP-8.

Claude-written (2026-11-20), workstream W1. Drawn with Pillow (no matplotlib in the image).
Shows the drawing area, walls, equipment, columns, the lines to mark with their ids and an
arrow at the end point, the dock pose, the reference marks, and a labelled grid every 0.5 m
(5 m on large plans) in drawing coordinates.
"""
from __future__ import annotations

import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

from .dxf_reader import LAYER_COLUMNS, LAYER_EQUIPMENT, LAYER_WALLS, ParsedPlan
from .geometry import Point, bbox, path_length

MAX_SIDE_PX = 1400
PAD_PX = 50
LINE_RGB = (200, 0, 160)
SHAPE_RGB = {LAYER_WALLS: ((90, 90, 90), None), LAYER_EQUIPMENT: ((120, 80, 40), (225, 195, 150)),
             LAYER_COLUMNS: ((40, 40, 50), (120, 120, 130))}


def _font(size: int):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:  # very old Pillow
        return ImageFont.load_default()


def render_preview(plan: ParsedPlan, ring: list[Point], title: str, out_path: Path) -> None:
    x0, y0, x1, y1 = bbox(ring)
    span = max(x1 - x0, y1 - y0)
    k = (MAX_SIDE_PX - 2 * PAD_PX) / span                     # pixels per meter
    w = int((x1 - x0) * k) + 2 * PAD_PX
    h = int((y1 - y0) * k) + 2 * PAD_PX + 30                  # room for the title

    def px(p: Point) -> tuple[float, float]:
        return PAD_PX + (p[0] - x0) * k, h - PAD_PX - (p[1] - y0) * k

    img = Image.new("RGB", (w, h), (255, 255, 255))
    d = ImageDraw.Draw(img)
    small, big = _font(14), _font(20)

    _grid(d, x0, y0, x1, y1, px, small)
    d.polygon([px(p) for p in ring], outline=(150, 150, 220), width=2)

    for sh in plan.shapes:
        outline, fill = SHAPE_RGB.get(sh.layer, ((90, 90, 90), None))
        pts = [px(p) for p in sh.points]
        if sh.kind in ("polygon", "circle") and len(pts) > 2:
            d.polygon(pts, outline=outline, fill=fill, width=2)
        else:
            d.line(pts, fill=outline, width=3)
        if sh.layer == LAYER_EQUIPMENT and span < 10:  # label boxes on small plans only
            cx, cy = px(_centroid(sh.points))
            d.text((cx, cy), sh.id, fill=(60, 40, 20), font=small, anchor="mm")

    for ln in plan.lines:
        pts = [px(p) for p in ln.points]
        d.line(pts, fill=LINE_RGB, width=4)
        _arrow(d, pts[-2], pts[-1], LINE_RGB)
        mid = _midpoint(ln.points)
        mx, my = px(mid)
        d.text((mx + 6, my - 6), ln.id, fill=LINE_RGB, font=big, anchor="ld")

    if plan.dock:
        cx, cy = px((plan.dock.x, plan.dock.y))
        r = max(6, 0.09 * k)
        d.ellipse((cx - r, cy - r, cx + r, cy + r), outline=(0, 140, 0), width=3)
        hd = math.radians(plan.dock.heading_deg)
        tip = px((plan.dock.x + math.cos(hd) * 2.2 * r / k, plan.dock.y + math.sin(hd) * 2.2 * r / k))
        _arrow(d, (cx, cy), tip, (0, 140, 0), shaft=True)
        d.text((cx, cy + r + 4), "DOCK", fill=(0, 120, 0), font=small, anchor="mt")

    for m in plan.ref_marks:
        cx, cy = px((m.x, m.y))
        d.line((cx - 8, cy, cx + 8, cy), fill=(0, 0, 200), width=2)
        d.line((cx, cy - 8, cx, cy + 8), fill=(0, 0, 200), width=2)
        d.text((cx + 6, cy + 6), m.id, fill=(0, 0, 200), font=small, anchor="la")

    n_warn = len(plan.warnings)
    total = sum(path_length(ln.points) for ln in plan.lines)
    d.text((PAD_PX, 12), f"{title}   {len(plan.lines)} lines, {total:.2f} m to mark, "
           f"{n_warn} warning{'s' if n_warn != 1 else ''}", fill=(0, 0, 0), font=big)
    img.save(out_path)


def _grid(d, x0, y0, x1, y1, px, font) -> None:
    span = max(x1 - x0, y1 - y0)
    step = 0.5 if span < 10 else 5.0
    gx = math.ceil(x0 / step) * step
    while gx <= x1:
        d.line((px((gx, y0)), px((gx, y1))), fill=(235, 235, 235), width=1)
        d.text(px((gx, y0)), f"{gx:g}", fill=(140, 140, 140), font=font, anchor="mt")
        gx += step
    gy = math.ceil(y0 / step) * step
    while gy <= y1:
        d.line((px((x0, gy)), px((x1, gy))), fill=(235, 235, 235), width=1)
        d.text(px((x0, gy)), f"{gy:g} ", fill=(140, 140, 140), font=font, anchor="rm")
        gy += step


def _arrow(d, a, b, rgb, shaft: bool = False) -> None:
    if shaft:
        d.line((a, b), fill=rgb, width=3)
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    size = 12
    left = (b[0] - size * math.cos(ang - 0.45), b[1] - size * math.sin(ang - 0.45))
    right = (b[0] - size * math.cos(ang + 0.45), b[1] - size * math.sin(ang + 0.45))
    d.polygon([b, left, right], fill=rgb)


def _midpoint(pts: list[Point]) -> Point:
    half = path_length(pts) / 2
    for a, b in zip(pts, pts[1:]):
        seg = math.dist(a, b)
        if seg >= half and seg > 0:
            t = half / seg
            return a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        half -= seg
    return pts[0]


def _centroid(pts: list[Point]) -> Point:
    return sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
