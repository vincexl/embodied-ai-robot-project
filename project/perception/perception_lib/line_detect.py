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

Real camera (2026-11-30): the ESP32-CAM's fixed lens is focused far away, so at 47 mm a
marker line is a soft stripe that only dips 15 to 25 % below the paper, and the LED lights
the view unevenly. With `flat` set (a photo of blank paper under the same LED, from
calibrate_camera_drive.py), step 1 divides the frame by it: the uneven light cancels, blank
paper comes out even to about 3 %, and `dark_ratio` can sit at 0.92.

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
    flat: np.ndarray | None = None  # blank-paper reference photo (real camera), or None
    flat_min: float = 8.0           # reference pixels darker than this are not trusted
    max_angle_deg: float = 30.0     # the line may differ this much from the expected direction
    #                                 (planned line, else the robot's x axis); 0 = any direction.
    #                                 On the car the view is wider than it is long, so a line
    #                                 crossing it has more pixels than the new stroke (2026-11-30).
    fill_bin_mm: float = 1.0        # ink fill: the line's visible stretch is cut into bins this long
    fill_edge_mm: float = 1.0       # ... leaving out this much at each end of the view
    fill_min_width_mm: float = 0.4  # ... and a bin is inked when it holds half the pixels that a
    #                                 stroke this wide would put in it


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
    darkness: float = float("nan")      # 1 - (ink brightness / paper brightness), mean over the stroke
    reason: str = ""
    fill: float = float("nan")          # share of the line's visible stretch that has ink, 0..1
    #                                     (nan = the frame could not be judged)
    visible_mm: float = float("nan")    # length of that visible stretch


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


def flat_field(gray: np.ndarray, flat: np.ndarray, floor: float = 8.0) -> np.ndarray:
    """Divide by the blank-paper reference; the paper comes out at 200 whatever the exposure."""
    f = np.asarray(flat, dtype=float)
    if f.shape != gray.shape:                  # reference taken at another resolution
        rows = (np.arange(gray.shape[0]) * f.shape[0] / gray.shape[0]).astype(int)
        cols = (np.arange(gray.shape[1]) * f.shape[1] / gray.shape[1]).astype(int)
        f = f[np.ix_(rows, cols)]
    ratio = gray / np.maximum(f, floor)
    return 200.0 * ratio / max(float(np.median(ratio)), 1e-6)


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


def fit_line(pts: np.ndarray, cfg: LineDetectConfig, rng: np.random.Generator,
             expected: np.ndarray | None = None
             ) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """RANSAC then banded PCA refit. Returns (center, unit direction, inlier mask).
    expected: unit direction the line should have; candidates further than cfg.max_angle_deg
    from it are not considered."""
    n = len(pts)
    if n < 2:
        return None
    limit = None
    if expected is not None and cfg.max_angle_deg > 0.0:
        limit = math.cos(math.radians(cfg.max_angle_deg))
    best_count, best = -1, None
    for _ in range(cfg.ransac_iters):
        i, j = rng.integers(0, n, size=2)
        d = pts[j] - pts[i]
        norm = math.hypot(*d)
        if norm < 2.0:                     # samples too close for a direction
            continue
        if limit is not None and abs(float(d @ expected)) / norm < limit:
            continue                       # not along the expected direction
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
        c_new, u_new = _pca_line(pts[mask])
        if limit is not None and abs(float(u_new @ expected)) < limit:
            break                          # the refit turned onto a crossing line: keep the last one
        c, u = c_new, u_new
    return c, u, mask


def visible_span(H: np.ndarray, w: int, h: int, c: np.ndarray, u: np.ndarray):
    """Range of t (mm) for which the line c + t u lies inside the camera's view, or None."""
    corners = apply(H, [[0.0, 0.0], [w - 1.0, 0.0], [w - 1.0, h - 1.0], [0.0, h - 1.0]])
    area = 0.0
    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        area += a[0] * b[1] - b[0] * a[1]
    sign = 1.0 if area > 0.0 else -1.0          # the homography may mirror the view
    t0, t1 = -math.inf, math.inf
    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        e = b - a
        inward = sign * np.array([-e[1], e[0]])
        num, den = float((a - c) @ inward), float(u @ inward)
        if abs(den) < 1e-12:
            if num > 0.0:
                return None                     # parallel to this edge and outside it
            continue
        if den > 0.0:
            t0 = max(t0, num / den)
        else:
            t1 = min(t1, num / den)
    return (t0, t1) if t1 > t0 else None


def ink_fill(H: np.ndarray, w: int, h: int, c: np.ndarray, u: np.ndarray, along: np.ndarray,
             cfg: LineDetectConfig, kept: float = 1.0) -> tuple[float, float]:
    """(share of the line's visible stretch that has ink, length of that stretch in mm).

    Claude-written (2026-11-30). 'present' only says that a line is in view: it cannot see a
    gap shorter than the view (31 mm on the car). Here the stretch of the fitted line inside
    the view is cut into bins of cfg.fill_bin_mm, and a bin counts as inked when it holds at
    least half the pixels that a stroke cfg.fill_min_width_mm wide would put in it. A solid
    stroke gives about 1, a stroke with gaps its inked share. along: positions of the line's
    ink pixels, mm from c. kept: share of the ink pixels left after subsampling."""
    span = visible_span(H, w, h, np.asarray(c, dtype=float), np.asarray(u, dtype=float))
    if span is None:
        return float("nan"), float("nan")
    t0, t1 = span[0] + cfg.fill_edge_mm, span[1] - cfg.fill_edge_mm
    if t1 - t0 < 2.0 * cfg.fill_bin_mm:
        return float("nan"), float("nan")
    nb = max(2, int(round((t1 - t0) / cfg.fill_bin_mm)))
    idx = np.floor((np.asarray(along, dtype=float) - t0) / (t1 - t0) * nb).astype(int)
    counts = np.bincount(idx[(idx >= 0) & (idx < nb)], minlength=nb)
    if not (counts > 0).any():
        return 0.0, float(t1 - t0)
    centre = [(w - 1) / 2.0, (h - 1) / 2.0]
    two = apply(H, [centre, [centre[0] + 1.0, centre[1]]])
    mm_per_px = float(np.linalg.norm(two[1] - two[0]))
    full = cfg.fill_min_width_mm * ((t1 - t0) / nb) / max(mm_per_px ** 2, 1e-9) * kept
    filled = counts >= max(3.0, 0.5 * full)
    return float(filled.mean()), float(t1 - t0)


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
    if cfg.flat is not None:
        gray = flat_field(gray, cfg.flat, cfg.flat_min)
    h, w = gray.shape
    bg = background(gray, cfg.block_px, cfg.background_pct)
    if float(np.median(bg)) < cfg.min_background:
        return LineResult(False, reason="image too dark")
    ink = gray < cfg.dark_ratio * bg
    vs, us = np.nonzero(ink)
    if len(us) < cfg.min_pixels:
        return LineResult(False, pixels=len(us), reason="no ink pixels", fill=0.0)
    rng = np.random.default_rng(seed)
    kept = 1.0                              # share of the ink pixels used (for the ink fill)
    if len(us) > cfg.max_pixels:
        kept = cfg.max_pixels / len(us)
        keep = rng.choice(len(us), cfg.max_pixels, replace=False)
        us, vs = us[keep], vs[keep]
    pts = apply(H, np.column_stack((us, vs)).astype(float))
    dark = 1.0 - gray[vs, us] / np.maximum(bg[vs, us], 1e-6)     # per ink pixel

    p0, d0 = (np.zeros(2), np.array([1.0, 0.0])) if planned is None else (
        np.asarray(planned[0], dtype=float), np.asarray(planned[1], dtype=float))
    d0 = d0 / np.linalg.norm(d0)
    if planned is not None:
        n0 = np.array([-d0[1], d0[0]])
        near = np.abs((pts - p0) @ n0) <= cfg.search_band_mm
        pts, dark = pts[near], dark[near]
        if len(pts) < cfg.min_pixels:
            return LineResult(False, pixels=len(pts), reason="no ink near the planned line",
                              fill=0.0)

    fit = fit_line(pts, cfg, rng, d0)
    if fit is None:
        return LineResult(False, pixels=len(pts), reason="no line fit", fill=0.0)
    c, u, mask = fit
    inl = pts[mask]
    along = (inl - c) @ u
    across = (inl - c) @ np.array([-u[1], u[0]])
    length = float(along.max() - along.min())
    width = float(4.0 * across.std())
    frac = mask.sum() / len(pts)
    result = LineResult(False, pixels=int(mask.sum()), width_mm=width, length_mm=length,
                        darkness=float(dark[mask].mean()))
    fill, result.visible_mm = ink_fill(H, w, h, c, u, along, cfg, kept)
    result.fill = 0.0                       # a frame that shows no usable line has no ink fill
    if mask.sum() < cfg.min_pixels:
        result.reason = "too few line pixels"
    elif length < cfg.min_length_mm:
        result.reason = "line too short"
        result.fill = fill                  # a short piece of a line is still ink
    elif width > cfg.max_width_mm:
        result.reason = "dark area too wide for a line"
    elif frac < cfg.min_inlier_fraction:
        result.reason = "ink pixels do not form one line"
    else:
        result.fill = fill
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
