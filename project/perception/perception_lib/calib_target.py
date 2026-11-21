"""Printable floor target for the downward camera, and its detector (VS-2).

Claude-written (2026-11-20). The target (target frame: origin at the pattern
center, x = the printed FORWARD arrow = robot +x, y = robot left, mm):

- four large dots on the corners of a square (side `square_mm`),
- one small orientation dot just ahead of the front-left corner; it breaks
  both the front/back and the left/right symmetry (so a mirrored image is
  still handled),
- a pen-tip crosshair at (crosshair_x_mm, crosshair_y_mm): the operator puts
  the pen tip on it, so the target frame is tied to the pen tip,
- outside the camera's view: robot center-line marks, a 50 mm scale bar to
  check the print scale, and the target's numbers in text.

Detection needs no OpenCV: threshold against a bright background estimate,
connected components, keep round blobs, pick the 4 large dots and the small
one, order the corners by their distance from the small dot, and fit the
homography to the 5 centers.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from .homography import apply, fit_homography
from .line_detect import background, box_blur, to_gray


@dataclass
class TargetSpec:
    square_mm: float = 30.0
    dot_diameter_mm: float = 6.0
    orient_diameter_mm: float = 3.5
    orient_x_mm: float = 23.0          # ahead of the front edge (+15)
    orient_y_mm: float = 9.0           # toward the left side
    crosshair_x_mm: float = 40.0       # pen tip relative to the pattern center
    crosshair_y_mm: float = 0.0

    def dots(self) -> dict[str, tuple[float, float, float]]:
        """name -> (x, y, diameter) in the target frame."""
        h = self.square_mm / 2.0
        d = self.dot_diameter_mm
        return {"FL": (h, h, d), "FR": (h, -h, d), "RL": (-h, h, d), "RR": (-h, -h, d),
                "OR": (self.orient_x_mm, self.orient_y_mm, self.orient_diameter_mm)}

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def scaled(cls, square_mm: float, crosshair_x_mm: float, crosshair_y_mm: float = 0.0):
        """The default layout scaled to another square size (small camera views)."""
        k = square_mm / 30.0
        return cls(square_mm=square_mm, dot_diameter_mm=round(6.0 * k, 2),
                   orient_diameter_mm=round(3.5 * k, 2), orient_x_mm=round(23.0 * k, 2),
                   orient_y_mm=round(9.0 * k, 2), crosshair_x_mm=crosshair_x_mm,
                   crosshair_y_mm=crosshair_y_mm)


def target_darkness(spec: TargetSpec, xy_mm: np.ndarray, with_crosshair: bool = True,
                    line_mm: float = 0.4) -> np.ndarray:
    """1 where the printed target is black, 0 on white paper; (N, 2) -> (N,)."""
    xy = np.asarray(xy_mm, dtype=float).reshape(-1, 2)
    dark = np.zeros(len(xy), dtype=bool)
    for x, y, dia in spec.dots().values():
        dark |= np.hypot(xy[:, 0] - x, xy[:, 1] - y) <= dia / 2.0
    if with_crosshair:
        dx = xy[:, 0] - spec.crosshair_x_mm
        dy = xy[:, 1] - spec.crosshair_y_mm
        arm = 8.0
        dark |= (np.abs(dx) <= line_mm / 2) & (np.abs(dy) <= arm)
        dark |= (np.abs(dy) <= line_mm / 2) & (np.abs(dx) <= arm)
        dark |= np.abs(np.hypot(dx, dy) - 4.0) <= line_mm / 2
    return dark.astype(float)


# ----- detection -----

def _components(mask: np.ndarray) -> list[np.ndarray]:
    """4-connected components of a boolean image: list of flat index arrays."""
    h, w = mask.shape
    flat = mask.ravel()
    label = np.full(flat.size, -1, dtype=np.int64)
    comps = []
    for seed in np.flatnonzero(flat):
        if label[seed] >= 0:
            continue
        label[seed] = len(comps)
        stack, members = [seed], []
        while stack:
            i = stack.pop()
            members.append(i)
            r, c = divmod(i, w)
            for j, ok in ((i - w, r > 0), (i + w, r < h - 1), (i - 1, c > 0), (i + 1, c < w - 1)):
                if ok and flat[j] and label[j] < 0:
                    label[j] = label[seed]
                    stack.append(j)
        comps.append(np.asarray(members))
    return comps


def find_dots(img: np.ndarray, dark_ratio: float = 0.6, min_area: int = 8) -> list[dict]:
    """Round dark blobs: centroid (u, v), area, fill. Blobs on the border are dropped."""
    gray = box_blur(to_gray(img), 3)
    h, w = gray.shape
    bg = background(gray, 16, 90.0)
    darkness = np.clip(bg - gray, 0, None)
    mask = gray < dark_ratio * bg
    blobs = []
    for comp in _components(mask):
        if len(comp) < min_area:
            continue
        rows, cols = np.divmod(comp, w)
        if rows.min() == 0 or cols.min() == 0 or rows.max() == h - 1 or cols.max() == w - 1:
            continue
        bh, bw = rows.max() - rows.min() + 1, cols.max() - cols.min() + 1
        fill = len(comp) / (math.pi / 4.0 * bh * bw)
        aspect = bw / bh
        if not (0.65 <= fill <= 1.15 and 0.5 <= aspect <= 2.0):
            continue
        wgt = darkness.ravel()[comp]
        u = float((cols * wgt).sum() / wgt.sum())
        v = float((rows * wgt).sum() / wgt.sum())
        blobs.append({"u": u, "v": v, "area": len(comp), "fill": fill})
    return blobs


def identify(blobs: list[dict], spec: TargetSpec) -> dict[str, tuple[float, float]]:
    """Name the 5 target dots among the blobs. Raises ValueError if not found."""
    if len(blobs) < 5:
        raise ValueError(f"found {len(blobs)} round dark blobs, need 5 (4 dots + the small one)")
    expect = (spec.orient_diameter_mm / spec.dot_diameter_mm) ** 2
    best = None
    by_area = sorted(blobs, key=lambda b: -b["area"])
    # Try each group of 4 consecutive large blobs with similar areas.
    for k in range(len(by_area) - 3):
        big = by_area[k:k + 4]
        med = float(np.median([b["area"] for b in big]))
        if max(b["area"] for b in big) > 1.6 * med or min(b["area"] for b in big) < 0.6 * med:
            continue
        rest = [b for b in blobs if b not in big]
        if not rest:
            continue
        small = min(rest, key=lambda b: abs(math.log(max(b["area"], 1) / (expect * med))))
        ratio = small["area"] / med
        if not (0.4 * expect <= ratio <= 2.0 * expect):
            continue
        best = (big, small)
        break
    if best is None:
        raise ValueError("could not find 4 equal dots and one small dot")
    big, small = best
    o = np.array([small["u"], small["v"]])
    order = sorted(big, key=lambda b: math.hypot(b["u"] - o[0], b["v"] - o[1]))
    names = ["FL", "FR", "RL", "RR"]          # by distance from the small dot
    found = {n: (b["u"], b["v"]) for n, b in zip(names, order)}
    found["OR"] = (small["u"], small["v"])
    return found


@dataclass
class CalibrationResult:
    H_pen: np.ndarray                 # pixel -> pen frame mm
    rms_mm: float
    max_err_mm: float
    pixels: dict
    target_yaw_deg: float             # target forward axis as seen in the image


def calibrate(img: np.ndarray, spec: TargetSpec) -> CalibrationResult:
    """Fit the floor homography from one frame of the target."""
    found = identify(find_dots(img), spec)
    dots = spec.dots()
    names = list(found)
    src = np.array([found[n] for n in names])
    dst_target = np.array([dots[n][:2] for n in names])
    H_target = fit_homography(src, dst_target)
    err = np.hypot(*(apply(H_target, src) - dst_target).T)
    # Target frame -> pen frame: the pen tip sits on the crosshair.
    T = np.array([[1.0, 0.0, -spec.crosshair_x_mm], [0.0, 1.0, -spec.crosshair_y_mm],
                  [0.0, 0.0, 1.0]])
    H_pen = T @ H_target
    fwd = np.array(found["FL"]) + np.array(found["FR"]) - np.array(found["RL"]) - np.array(found["RR"])
    yaw = math.degrees(math.atan2(-fwd[0], -fwd[1]))   # 0 = forward is image-up
    return CalibrationResult(H_pen=H_pen / H_pen[2, 2], rms_mm=float(np.sqrt((err ** 2).mean())),
                             max_err_mm=float(err.max()), pixels=found, target_yaw_deg=yaw)
