#!/usr/bin/env python3
"""Draw the printable downward-camera calibration target (VS-2) as PNG and PDF.

Claude-written (2026-11-20). Prints at 100 % scale on US Letter: check the
50 mm scale bar with a ruler after printing. The crosshair position defaults to
the pen tip minus the camera center from cad_offsets.yaml, and the dot square
to 45 % of the camera's shorter floor view, so the dot pattern lands under the
camera when the pen tip is on the crosshair.

    python3 make_target.py                        # -> ../config/target/
    python3 make_target.py --crosshair-x 40 --out /tmp/target
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception_lib.calib_target import TargetSpec, target_darkness  # noqa: E402
from perception_lib.offsets import load_offsets  # noqa: E402

PAGE_MM = (215.9, 279.4)        # US Letter, portrait


def render_page(spec: TargetSpec, dpi: int) -> Image.Image:
    px_per_mm = dpi / 25.4
    w, h = (int(round(PAGE_MM[0] * px_per_mm)), int(round(PAGE_MM[1] * px_per_mm)))
    # Pattern center low on the page, so the crosshair (ahead = up, ~12 cm on the
    # CAD robot) and the arrow above it fit.
    cx, cy = w / 2.0, h - 70.0 * px_per_mm
    # Page pixel -> target mm: forward (x) is page-up, left (y) is page-left.
    cols, rows = np.meshgrid(np.arange(w), np.arange(h))
    x_mm = (cy - rows.ravel()) / px_per_mm
    y_mm = (cx - cols.ravel()) / px_per_mm
    dark = target_darkness(spec, np.column_stack((x_mm, y_mm))).reshape(h, w)
    img = Image.fromarray((255 * (1 - dark)).astype(np.uint8), "L")
    d = ImageDraw.Draw(img)

    def pt(x_t: float, y_t: float) -> tuple[float, float]:
        return (cx - y_t * px_per_mm, cy - x_t * px_per_mm)

    lw = max(1, int(0.4 * px_per_mm))
    # Robot center line (x axis), kept out of the camera's view (about +-2 x square)
    # and away from the crosshair.
    reach = 2.2 * spec.square_mm
    cxh = spec.crosshair_x_mm
    segments = [(-65.0, -reach)]
    if cxh - 15 > reach:
        segments.append((reach, cxh - 15))
    segments.append((cxh + 15, cxh + 40))
    for x0, x1 in segments:
        d.line([pt(x0, 0), pt(x1, 0)], fill=0, width=lw)
    # FORWARD arrow beyond the crosshair.
    tip = pt(cxh + 50, 0)
    d.polygon([tip, pt(cxh + 42, 4), pt(cxh + 42, -4)], fill=0)
    d.text(pt(cxh + 54, 12), "FORWARD (robot +x)", fill=0)
    # 50 mm scale bar, lower left.
    bar_y = h - 25 * px_per_mm
    d.line([(20 * px_per_mm, bar_y), (70 * px_per_mm, bar_y)], fill=0, width=lw * 2)
    for x in (20, 70):
        d.line([(x * px_per_mm, bar_y - 3 * px_per_mm), (x * px_per_mm, bar_y + 3 * px_per_mm)],
               fill=0, width=lw)
    d.text((20 * px_per_mm, bar_y + 5 * px_per_mm), "50 mm: check with a ruler", fill=0)
    lines = [
        "Downward camera target (VS-2). Print at 100 % (no fit-to-page).",
        f"Dots: square {spec.square_mm} mm, diameter {spec.dot_diameter_mm} mm; small dot "
        f"{spec.orient_diameter_mm} mm at ({spec.orient_x_mm}, {spec.orient_y_mm}).",
        f"Crosshair (pen tip) at x={spec.crosshair_x_mm} mm, y={spec.crosshair_y_mm} mm "
        "from the pattern center.",
        "Tape flat, robot center line on the long center line, pen tip on the crosshair.",
    ]
    for k, text in enumerate(lines):
        d.text((20 * px_per_mm, (12 + 5 * k) * px_per_mm), text, fill=0)
    return img


def main() -> None:
    off = load_offsets()
    default_x = 1000.0 * (off.pen_tip.x - off.camera_down.x)
    default_y = 1000.0 * (off.pen_tip.y - off.camera_down.y)
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--crosshair-x", type=float, default=default_x,
                    help="pen tip ahead of the pattern center, mm (default from offsets)")
    ap.add_argument("--crosshair-y", type=float, default=default_y)
    # Default square: 45 % of the camera's shorter floor view (image height), from the CAD.
    cam = off.camera
    view_short = (2000.0 * cam["height_above_floor"] * math.tan(cam["horizontal_fov"] / 2)
                  * cam["height"] / cam["width"])
    ap.add_argument("--square", type=float, default=float(math.floor(0.45 * view_short)),
                    help="dot square side, mm (default from the camera view)")
    ap.add_argument("--dpi", type=int, default=300)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "config" / "target"))
    a = ap.parse_args()
    spec = TargetSpec.scaled(a.square, round(a.crosshair_x, 2), round(a.crosshair_y, 2))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    img = render_page(spec, a.dpi)
    img.save(out / "camera_target.png", dpi=(a.dpi, a.dpi))
    img.save(out / "camera_target.pdf", resolution=float(a.dpi))
    (out / "camera_target.json").write_text(json.dumps(spec.to_dict(), indent=2) + "\n",
                                            encoding="utf-8")
    print(f"wrote {out}/camera_target.png, .pdf and .json (offsets: {off.source})")


if __name__ == "__main__":
    main()
