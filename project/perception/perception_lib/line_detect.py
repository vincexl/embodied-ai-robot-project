"""Downward-camera ink line detector (VS-3), numpy only.

Claude-written (2026-11-20). Per frame:

1. Grayscale, light blur.
2. Background = a bright percentile per block, so the paper's (or the sim
   floor's) brightness is estimated even under a wide dark ink stroke and with
   uneven lighting. Ink = pixels darker than `dark_ratio` times the background.
3. Ink pixels go through the floor homography into the pen frame (mm).
4. RANSAC finds the dominant straight line; then a least-squares (PCA) refit on
   every ink pixel within a band around it, repeated, centers the fit on the
   stroke even when the stroke is wider than the RANSAC band.
5. The line counts as present if enough pixels fit, it spans enough length,
   and it is not too wide (a shadow or a dark object is not a line).

Offset and angle are measured against the planned line, given in the pen frame
(default: the robot's own x axis through the pen tip, which is where the ink
should be when the robot follows its line). offset_mm > 0 = ink to the left
of the planned direction of travel.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import wrap_line_angle
from .homography import apply


@dataclass
class LineDetectConfig:
    blur_px: int = 3                # box blur before thresholding (odd)
    block_px: int = 16              # background block size
    background_pct: float = 90.0    # bright percentile inside each block
    dark_ratio: float = 0.70        # ink if pixel < dark_ratio * background
    min_background: float = 25.0    # darker image = no usable picture
    min_pixels: int = 40
    min_length_mm: float = 10.0     # visible length along the line
    max_width_mm: float = 12.0      # 4 * std across the line
    ransac_iters: int = 150
    ransac_band_mm: float = 1.5
    refit_band_mm: float = 8.0      # half width of the band used for the refit
    min_inlier_fraction: float = 0.4
    search_band_mm: float = 30.0    # with a planned line: only look this close to it
    max_pixels: int = 4000          # subsample above this, for speed


@dataclass
class LineResult:
    present: bool
    offset_mm: float = float("nan")
    angle_deg: float = float("nan")
    point_mm: tuple = (float("nan"), float("nan"))     # on the line, pen frame
    direction: tuple = (float("nan"), float("nan"))
    pixels: int = 0
    width_mm: float = float("nan")
    length_mm: float = float("nan")
    reason: str = ""


def to_gray(img: np.ndarray) -> np.ndarray:
    """uint8 (H, W) or (H, W, 3) -> float gray (H, W)."""
    a = np.asarray(img)
    if a.ndim == 3:
        a = a[..., :3].astype(float) @ np.array([0.299, 0.587, 0.114])
    return a.astype(float)


def box_blur(a: np.ndarray, k: int) -> np.ndarray:
    """Mean filter with an odd k x k box, edges replicated (integral image)."""
    if k <= 1:
        return a
    r = k // 2
    p = np.pad(a, r + 1, mode="edge")
    s = p.cumsum(axis=0).cumsum(axis=1)
    h, w = a.shape
    out = (s[k:k + h, k:k + w] - s[0:h, k:k + w] - s[k:k + h, 0:w] + s[0:h, 0:w])
    return out / (k * k)


def background(gray: np.ndarray, block: int, pct: float) -> np.ndarray:
    """Bright-percentile background, one value per block, smoothed back to full size."""
    h, w = gray.shape
    hb, wb = -(-h // block), -(-w // block)
    p = np.pad(gray, ((0, hb * block - h), (0, wb * block - w)), mode="edge")
    blocks = p.reshape(hb, block, wb, block).transpose(0, 2, 1, 3).reshape(hb, wb, -1)
    level = np.percentile(blocks, pct, axis=2)
    # One block may sit entirely on ink; take the brightest neighbour instead.
    padded = np.pad(level, 1, mode="edge")
    neigh = np.stack([padded[i:i + hb, j:j + wb] for i in range(3) for j in range(3)])
    level = np.maximum(level, np.median(neigh, axis=0))
    full = np.repeat(np.repeat(level, block, axis=0), block, axis=1)[:h, :w]
    return box_blur(full, block + 1 if block % 2 == 0 else block)


def _pca_line(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    return c, vt[0]


def fit_line(pts: np.ndarray, cfg: LineDetectConfig,
             rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """RANSAC then banded PCA refit. Returns (center, unit direction, inlier mask)."""
    n = len(pts)
    if n < 2:
        return None
    best_count, best = -1, None
    for _ in range(cfg.ransac_iters):
        i, j = rng.integers(0, n, size=2)
        d = pts[j] - pts[i]
        norm = math.hypot(*d)
        if norm < 2.0:                     # samples too close for a direction
            continue
        normal = np.array([-d[1], d[0]]) / norm
        count = int((np.abs((pts - pts[i]) @ normal) <= cfg.ransac_band_mm).sum())
        if count > best_count:
            best_count, best = count, (pts[i], d / norm)
    if best is None:
        return None
    c, u = best
    mask = np.zeros(n, dtype=bool)
    for _ in range(4):
        normal = np.array([-u[1], u[0]])
        mask = np.abs((pts - c) @ normal) <= cfg.refit_band_mm
        if mask.sum() < 2:
            return None
        c, u = _pca_line(pts[mask])
    return c, u, mask


def detect_line(img: np.ndarray, H: np.ndarray, cfg: LineDetectConfig | None = None,
                planned: tuple | None = None, ref_mm: tuple | None = None,
                seed: int = 0) -> LineResult:
    """Find the ink line in one frame.

    H: pixel -> pen-frame mm homography. planned: (point_mm, direction) of the
    planned line in the pen frame, or None for the robot's x axis. ref_mm: where
    the offset is measured (default: the camera footprint center).
    """
    cfg = cfg or LineDetectConfig()
    gray = box_blur(to_gray(img), cfg.blur_px)
    h, w = gray.shape
    bg = background(gray, cfg.block_px, cfg.background_pct)
    if float(np.median(bg)) < cfg.min_background:
        return LineResult(False, reason="image too dark")
    ink = gray < cfg.dark_ratio * bg
    vs, us = np.nonzero(ink)
    if len(us) < cfg.min_pixels:
        return LineResult(False, pixels=len(us), reason="no ink pixels")
    rng = np.random.default_rng(seed)
    if len(us) > cfg.max_pixels:
        keep = rng.choice(len(us), cfg.max_pixels, replace=False)
        us, vs = us[keep], vs[keep]
    pts = apply(H, np.column_stack((us, vs)).astype(float))

    p0, d0 = (np.zeros(2), np.array([1.0, 0.0])) if planned is None else (
        np.asarray(planned[0], dtype=float), np.asarray(planned[1], dtype=float))
    d0 = d0 / np.linalg.norm(d0)
    if planned is not None:
        n0 = np.array([-d0[1], d0[0]])
        pts = pts[np.abs((pts - p0) @ n0) <= cfg.search_band_mm]
        if len(pts) < cfg.min_pixels:
            return LineResult(False, pixels=len(pts), reason="no ink near the planned line")

    fit = fit_line(pts, cfg, rng)
    if fit is None:
        return LineResult(False, pixels=len(pts), reason="no line fit")
    c, u, mask = fit
    inl = pts[mask]
    along = (inl - c) @ u
    across = (inl - c) @ np.array([-u[1], u[0]])
    length = float(along.max() - along.min())
    width = float(4.0 * across.std())
    frac = mask.sum() / len(pts)
    result = LineResult(False, pixels=int(mask.sum()), width_mm=width, length_mm=length)
    if mask.sum() < cfg.min_pixels:
        result.reason = "too few line pixels"
    elif length < cfg.min_length_mm:
        result.reason = "line too short"
    elif width > cfg.max_width_mm:
        result.reason = "dark area too wide for a line"
    elif frac < cfg.min_inlier_fraction:
        result.reason = "ink pixels do not form one line"
    else:
        if ref_mm is None:
            ref_mm = apply(H, [[(w - 1) / 2.0, (h - 1) / 2.0]])[0]
        ref = np.asarray(ref_mm, dtype=float)
        q = c + ((ref - c) @ u) * u            # detected line point nearest the reference
        offset = float(d0[0] * (q - p0)[1] - d0[1] * (q - p0)[0])
        angle = wrap_line_angle(math.atan2(u[1], u[0]) - math.atan2(d0[1], d0[0]))
        result.present = True
        result.offset_mm = offset
        result.angle_deg = math.degrees(angle)
        result.point_mm = (float(q[0]), float(q[1]))
        result.direction = (float(u[0]), float(u[1]))
        result.reason = "ok"
    return result
