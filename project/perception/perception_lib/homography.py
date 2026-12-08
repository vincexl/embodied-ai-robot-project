"""Floor-plane homography for the downward camera (VS-2), numpy only.

Claude-written (2026-11-20). The container has no OpenCV, so the DLT is written
out here (Hartley normalization, SVD).

Frames:
- image: u to the right, v down, pixels.
- pen frame: origin at the pen tip, x forward (robot +x), y to the robot's
  left, millimeters, on the floor plane. The homography H maps [u, v, 1] to
  [x, y, 1] in this frame (up to scale).
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml


def apply(H: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Map (N, 2) points through a homography."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    hom = np.column_stack((pts, np.ones(len(pts)))) @ np.asarray(H, dtype=float).T
    return hom[:, :2] / hom[:, 2:3]


def _normalizer(pts: np.ndarray) -> np.ndarray:
    c = pts.mean(axis=0)
    d = np.sqrt(((pts - c) ** 2).sum(axis=1)).mean()
    s = math.sqrt(2.0) / max(d, 1e-12)
    return np.array([[s, 0, -s * c[0]], [0, s, -s * c[1]], [0, 0, 1.0]])


def fit_homography(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """Least-squares DLT from at least 4 point pairs: dst ~ H src."""
    src = np.asarray(src, dtype=float).reshape(-1, 2)
    dst = np.asarray(dst, dtype=float).reshape(-1, 2)
    if len(src) < 4:
        raise ValueError("a homography needs at least 4 points")
    Ts, Td = _normalizer(src), _normalizer(dst)
    s = apply(Ts, src)
    d = apply(Td, dst)
    rows = []
    for (x, y), (u, v) in zip(s, d):
        rows.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        rows.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, vt = np.linalg.svd(np.asarray(rows))
    Hn = vt[-1].reshape(3, 3)
    H = np.linalg.inv(Td) @ Hn @ Ts
    return H / H[2, 2]


def local_scale_mm_per_px(H: np.ndarray, u: float, v: float) -> tuple[float, float, float]:
    """mm per pixel at (u, v): along u, along v, and the area-equivalent mean."""
    eps = 0.5
    p = apply(H, [[u, v], [u + eps, v], [u, v + eps]])
    su = float(np.hypot(*(p[1] - p[0]))) / eps
    sv = float(np.hypot(*(p[2] - p[0]))) / eps
    ju, jv = (p[1] - p[0]) / eps, (p[2] - p[0]) / eps
    area = abs(ju[0] * jv[1] - ju[1] * jv[0])
    return su, sv, math.sqrt(area)


def pinhole_down_homography(width: int, height: int, hfov_deg: float, height_m: float,
                            cam_x_mm: float, cam_y_mm: float, yaw_deg: float = 0.0) -> np.ndarray:
    """H for an ideal camera looking straight down, image top = robot forward.

    cam_x_mm, cam_y_mm: where the optical axis meets the floor, in the pen
    frame. Used for the simulated camera and as the uncalibrated default.
    """
    f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    cx, cy = (width - 1) / 2.0, (height - 1) / 2.0
    k = 1000.0 * height_m / f                  # mm per pixel at the floor
    th = math.radians(yaw_deg)
    c, s = math.cos(th), math.sin(th)
    # a = forward = (cy - v) k,  b = left = (cx - u) k, then rotate by yaw.
    A = np.array([[0.0, -k, cy * k],           # a
                  [-k, 0.0, cx * k]])          # b
    R = np.array([[c, -s], [s, c]])
    M = R @ A
    H = np.vstack((M, [0.0, 0.0, 1.0]))
    H[0, 2] += cam_x_mm
    H[1, 2] += cam_y_mm
    return H


# ----- config file (project/perception/config/camera_down.yaml) -----

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"
DEFAULT_CONFIG = CONFIG_DIR / "camera_down.yaml"


def save_config(path: str | Path, H: np.ndarray, width: int, height: int,
                pen_tip_in_base_m: tuple[float, float], calibrated: bool,
                extra: dict | None = None) -> dict:
    """Write camera_down.yaml and return the dictionary written."""
    H = np.asarray(H, dtype=float) / H[2, 2]
    center = apply(H, [[(width - 1) / 2.0, (height - 1) / 2.0]])[0]
    corners = apply(H, [[0, 0], [width - 1, 0], [width - 1, height - 1], [0, height - 1]])
    su, sv, s = local_scale_mm_per_px(H, (width - 1) / 2.0, (height - 1) / 2.0)
    data = {
        "calibrated": bool(calibrated),
        "image_width": int(width),
        "image_height": int(height),
        "homography_pixel_to_pen_mm": [[round(float(v), 9) for v in row] for row in H],
        "mm_per_px": round(float(s), 4),
        "mm_per_px_u": round(float(su), 4),
        "mm_per_px_v": round(float(sv), 4),
        "camera_center_from_pen_mm": [round(float(center[0]), 2), round(float(center[1]), 2)],
        "footprint_corners_pen_mm": [[round(float(a), 1), round(float(b), 1)] for a, b in corners],
        "pen_tip_in_base_m": [float(pen_tip_in_base_m[0]), float(pen_tip_in_base_m[1])],
    }
    data["camera_center_in_base_m"] = [
        round(data["pen_tip_in_base_m"][0] + float(center[0]) / 1000.0, 4),
        round(data["pen_tip_in_base_m"][1] + float(center[1]) / 1000.0, 4)]
    if extra:
        data.update(extra)
    Path(path).write_text(
        "# Downward camera floor calibration (VS-2). Written by calibrate_camera.py or\n"
        "# calibrated: false = the ideal-pinhole placeholder (calibrate_camera.py --default).\n"
        + yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return data


def load_config(path: str | Path | None = None) -> dict:
    p = Path(path) if path else DEFAULT_CONFIG
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    data["H"] = np.asarray(data["homography_pixel_to_pen_mm"], dtype=float)
    return data


def load_flat_field(data: dict, path: str | Path | None = None) -> np.ndarray | None:
    """The blank-paper reference photo named by `flat_field:` in the calibration file (a
    grayscale image next to the yaml), as a float array, or None if the file names none."""
    name = data.get("flat_field")
    if not name:
        return None
    from PIL import Image          # Pillow is only needed with a real camera
    base = (Path(path) if path else DEFAULT_CONFIG).parent
    return np.asarray(Image.open(base / name).convert("L")).astype(float)
