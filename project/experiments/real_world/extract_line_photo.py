#!/usr/bin/env python3
"""Measure drawn lines from a square-on photo of the sheet (AC-1..AC-3 ground truth).

Claude-written, 2026-11-20.

Method:
  1. You give the pixel position of the four reference marks R1..R4 (read them
     in any image viewer, at the mark's center). Their drawing positions come from
     reference_marks.json beside mission.json (W1).
  2. A homography maps drawing coordinates to pixels (direct linear transform on
     the four marks), so lens tilt and scale drop out. A photo that is not square-on
     still works, but lens distortion does not, so keep the line away from the
     image edges and check it with the scale bar (step 4).
  3. For every 1 mm station along the planned line (from 40 mm before its start to
     40 mm past its end), the image is sampled across the line (+-30 mm, 0.25 mm
     steps). Ink is the dark part: threshold by Otsu on the sampled band. The ink
     center at a station is the darkness-weighted mean offset. Stations with no
     ink are not points (that is how the ends are found).
  4. Optional: --scale-px gives two pixel points a known distance apart (a steel
     rule in the photo); the script reports the scale error of the homography there.

Output: CSV of ink points (x_m, y_m, in the drawing frame) per line, and the
score of each line (scoring.lines). enter_line.py --photo-csv reads the CSV.

    python3 extract_line_photo.py photo.jpg --mission <run>/mission.json \
        --marks "R1=412,2988;R2=3620,2975;R3=3633,611;R4=405,598" --lines L1 L2 --out <run>/measured/photo_L1L2.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(PROJECT, "tests"))
from scoring import lines as L, runfolder as rf  # noqa: E402

STATION_MM = 1.0
BAND_MM = 30.0
STEP_MM = 0.25
OVERRUN_MM = 40.0
MIN_INK_PX = 2          # samples above threshold needed at a station to call it ink


def homography(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """3x3 H with dst ~ H @ [src, 1], from >= 4 point pairs (normalized DLT)."""
    def norm(p):
        c = p.mean(axis=0)
        s = np.sqrt(2) / np.mean(np.linalg.norm(p - c, axis=1))
        return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1]])
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    ts, td = norm(src), norm(dst)
    a = []
    for (x, y), (u, v) in zip(_apply(ts, src), _apply(td, dst)):
        a.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        a.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.array(a))
    h = vt[-1].reshape(3, 3)
    h = np.linalg.inv(td) @ h @ ts
    return h / h[2, 2]


def _apply(h: np.ndarray, pts: np.ndarray) -> np.ndarray:
    p = np.column_stack([pts, np.ones(len(pts))]) @ h.T
    return p[:, :2] / p[:, 2:3]


def apply_h(h: np.ndarray, pts) -> np.ndarray:
    return _apply(h, np.asarray(pts, float).reshape(-1, 2))


def bilinear(img: np.ndarray, px: np.ndarray) -> np.ndarray:
    """Sample a grayscale image at fractional pixel positions (x = column, y = row); NaN outside."""
    x, y = px[..., 0], px[..., 1]
    h, w = img.shape
    ok = (x >= 0) & (y >= 0) & (x <= w - 1) & (y <= h - 1)
    x0 = np.clip(np.floor(x).astype(int), 0, w - 2)
    y0 = np.clip(np.floor(y).astype(int), 0, h - 2)
    fx, fy = np.clip(x - x0, 0, 1), np.clip(y - y0, 0, 1)
    v = (img[y0, x0] * (1 - fx) * (1 - fy) + img[y0, x0 + 1] * fx * (1 - fy)
         + img[y0 + 1, x0] * (1 - fx) * fy + img[y0 + 1, x0 + 1] * fx * fy)
    return np.where(ok, v, np.nan)


def otsu(values: np.ndarray) -> float:
    v = values[np.isfinite(values)]
    hist, edges = np.histogram(v, bins=256)
    p = hist / hist.sum()
    mids = (edges[:-1] + edges[1:]) / 2
    w0 = np.cumsum(p)
    m0 = np.cumsum(p * mids)
    mt = m0[-1]
    with np.errstate(divide="ignore", invalid="ignore"):
        between = (mt * w0 - m0) ** 2 / (w0 * (1 - w0))
    return float(mids[int(np.nanargmax(between))])


def extract_line(img: np.ndarray, h_mm_to_px: np.ndarray, p0_m, p1_m) -> np.ndarray:
    """Ink points (N x 2, meters) along the planned segment p0 -> p1."""
    p0, p1 = np.asarray(p0_m, float) * 1000.0, np.asarray(p1_m, float) * 1000.0
    length = float(np.linalg.norm(p1 - p0))
    u = (p1 - p0) / length
    n = np.array([-u[1], u[0]])
    s = np.arange(-OVERRUN_MM, length + OVERRUN_MM + 1e-9, STATION_MM)
    d = np.arange(-BAND_MM, BAND_MM + 1e-9, STEP_MM)
    grid = p0 + s[:, None, None] * u + d[None, :, None] * n          # S x D x 2, mm
    px = apply_h(h_mm_to_px, grid.reshape(-1, 2)).reshape(len(s), len(d), 2)
    val = bilinear(img, px)
    dark = np.nanmax(val) - val                                      # ink is dark: make it large
    thr = otsu(dark)
    ink = np.where(dark > thr, dark - thr, 0.0)
    ink = np.nan_to_num(ink)
    count = (ink > 0).sum(axis=1)
    keep = count >= MIN_INK_PX
    # Take the ink blob nearest the line at each station, not stray marks elsewhere in the band.
    off = np.full(len(s), np.nan)
    for i in np.nonzero(keep)[0]:
        on = ink[i] > 0
        idx = np.nonzero(on)[0]
        groups = np.split(idx, np.nonzero(np.diff(idx) > 1)[0] + 1)
        g = min(groups, key=lambda gi: abs(d[gi].mean()))
        off[i] = float(np.sum(d[g] * ink[i, g]) / np.sum(ink[i, g]))
    ok = np.isfinite(off)
    pts = p0 + s[ok, None] * u + off[ok, None] * n
    return pts / 1000.0


def parse_marks(text: str) -> dict:
    out = {}
    for part in text.split(";"):
        if part.strip():
            k, v = part.split("=")
            x, y = v.split(",")
            out[k.strip()] = (float(x), float(y))
    return out


def measure(img: np.ndarray, mission: dict, marks_xy: list[dict], marks_px: dict, line_ids=None) -> dict:
    ids = [m["id"] for m in marks_xy if m["id"] in marks_px]
    if len(ids) < 4:
        raise SystemExit(f"need four reference marks with pixel positions, got {ids}")
    dst = np.array([marks_px[i] for i in ids])
    src = np.array([[m["x"] * 1000.0, m["y"] * 1000.0] for m in marks_xy if m["id"] in ids])
    h = homography(src, dst)
    resid = float(np.max(np.linalg.norm(apply_h(h, src) - dst, axis=1)))
    out = {"homography_mm_to_px": h.tolist(), "mark_residual_px": resid, "lines": {}}
    for ln in mission["lines"]:
        if line_ids and ln["id"] not in line_ids:
            continue
        for k, (a, b) in enumerate(L.segments_of(ln)):
            pts = extract_line(img, h, a, b)
            out["lines"][(ln["id"], k)] = pts
    return out


def load_gray(path: str) -> np.ndarray:
    from PIL import Image
    return np.asarray(Image.open(path).convert("L"), float)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("photo")
    ap.add_argument("--mission", required=True)
    ap.add_argument("--marks", required=True, help='pixel centers: "R1=x,y;R2=x,y;R3=x,y;R4=x,y"')
    ap.add_argument("--lines", nargs="*")
    ap.add_argument("--out", required=True, help="CSV of ink points")
    ap.add_argument("--scale-px", default=None, help='"x1,y1,x2,y2,mm": a known length in the photo')
    args = ap.parse_args()
    mission = rf.load_mission(args.mission)
    marks = rf.reference_marks(args.mission)
    res = measure(load_gray(args.photo), mission, marks, parse_marks(args.marks), args.lines)
    print(f"homography from {len(marks)} marks, largest mark residual {res['mark_residual_px']:.2f} px")
    if args.scale_px:
        x1, y1, x2, y2, mm = (float(v) for v in args.scale_px.split(","))
        h_inv = np.linalg.inv(np.array(res["homography_mm_to_px"]))
        a, b = apply_h(h_inv, [[x1, y1], [x2, y2]])
        print(f"scale check: {np.linalg.norm(b - a):.2f} mm measured vs {mm:.2f} mm true")
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["line_id", "segment", "x_m", "y_m"])
        for (lid, k), pts in res["lines"].items():
            for x, y in pts:
                w.writerow([lid, k, f"{x:.5f}", f"{y:.5f}"])
    by_id = {ln["id"]: ln for ln in mission["lines"]}
    for (lid, k), pts in res["lines"].items():
        sc = L.score_line({(lid, k): pts}, by_id[lid])
        wv = sc["worst"]
        print(f"{lid}: {len(pts)} points, straightness {wv['straightness_max_mm']:.2f} mm, "
              f"position {wv['position_error_mm']:.1f} mm, heading {wv['heading_error_deg']:.2f} deg, "
              f"{'PASS' if sc['passed'] else 'FAIL'}")
    with open(os.path.splitext(args.out)[0] + "_meta.json", "w") as fh:
        json.dump({"photo": os.path.basename(args.photo), "marks_px": parse_marks(args.marks),
                   "mark_residual_px": res["mark_residual_px"],
                   "homography_mm_to_px": res["homography_mm_to_px"]}, fh, indent=2)


if __name__ == "__main__":
    main()
