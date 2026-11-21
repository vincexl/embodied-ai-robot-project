"""Synthetic lidar scans and camera images for the W4 tests.

Claude-written (2026-11-20). Test-only stand-ins for the sim (W2):
- scan(): ray-casts a 720-bin LaserScan against polygons and circles,
- render_floor(): draws what a downward camera sees through a homography,
  with supersampling, lighting gradient, blur and noise.
"""

from __future__ import annotations

import math

import numpy as np

from perception_lib.geometry import Pose2D, polygon_edges
from perception_lib.homography import apply
from perception_lib.line_detect import box_blur

N_BINS = 720
ANGLE_MIN = -math.pi
ANGLE_INC = 2 * math.pi / N_BINS


def _ray_segments(origin, dirs, segs):
    """Range along each ray to the nearest segment (inf if none)."""
    o = np.asarray(origin)
    best = np.full(len(dirs), np.inf)
    for x1, y1, x2, y2 in segs:
        e = np.array([x2 - x1, y2 - y1])
        denom = dirs[:, 0] * (-e[1]) - dirs[:, 1] * (-e[0])
        w = np.array([x1, y1]) - o
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (w[0] * (-e[1]) - w[1] * (-e[0])) / denom
            s = (dirs[:, 0] * w[1] - dirs[:, 1] * w[0]) / denom
        hit = (np.abs(denom) > 1e-12) & (t > 0) & (s >= 0) & (s <= 1)
        best = np.where(hit & (t < best), t, best)
    return best


def _ray_circles(origin, dirs, circles):
    o = np.asarray(origin)
    best = np.full(len(dirs), np.inf)
    for cx, cy, r in circles:
        oc = o - np.array([cx, cy])
        b = dirs @ oc
        c = oc @ oc - r * r
        disc = b * b - c
        t = -b - np.sqrt(np.maximum(disc, 0))
        hit = (disc >= 0) & (t > 0)
        best = np.where(hit & (t < best), t, best)
    return best


def scan(pose: Pose2D, polygons=(), circles=(), lidar_xy=(0.061, 0.0), noise_m=0.0,
         range_min=0.12, rng=None) -> np.ndarray:
    """720 ranges from the lidar at pose + lidar offset, ROS convention."""
    lid = pose.to_map(np.array(lidar_xy))[0]
    ang = ANGLE_MIN + ANGLE_INC * np.arange(N_BINS) + pose.yaw
    dirs = np.column_stack((np.cos(ang), np.sin(ang)))
    segs = np.vstack([polygon_edges(p) for p in polygons]) if polygons else np.zeros((0, 4))
    r = np.minimum(_ray_segments(lid, dirs, segs), _ray_circles(lid, dirs, circles))
    if noise_m and rng is not None:
        r = r + rng.normal(0, noise_m, size=r.shape)
    r[r < range_min] = np.inf
    return r


def render_floor(H_pix_to_mm: np.ndarray, width: int, height: int, darkness_fn,
                 paper: float = 230.0, ink: float = 35.0, supersample: int = 3,
                 gradient: float = 0.0, blur_px: int = 0, noise: float = 0.0,
                 seed: int = 0) -> np.ndarray:
    """uint8 image of a floor whose darkness (0..1) at pen-frame mm is darkness_fn(xy)."""
    s = supersample
    offs = (np.arange(s) + 0.5) / s - 0.5
    us, vs = np.meshgrid(np.arange(width), np.arange(height))
    acc = np.zeros((height, width))
    for du in offs:
        for dv in offs:
            pts = np.column_stack(((us + du).ravel(), (vs + dv).ravel()))
            acc += darkness_fn(apply(H_pix_to_mm, pts)).reshape(height, width)
    dark = acc / (s * s)
    light = paper * (1.0 - gradient * (us / max(width - 1, 1)))   # uneven lighting
    img = light * (1 - dark) + ink * dark
    if blur_px > 1:
        img = box_blur(img, blur_px)
    if noise:
        img = img + np.random.default_rng(seed).normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def line_darkness(p0_mm, angle_deg: float, width_mm: float):
    """Darkness function of an infinite straight stroke through p0 at angle."""
    p0 = np.asarray(p0_mm, dtype=float)
    a = math.radians(angle_deg)
    n = np.array([-math.sin(a), math.cos(a)])

    def fn(xy):
        return (np.abs((xy - p0) @ n) <= width_mm / 2).astype(float)
    return fn


def dashed_line_darkness(p0_mm, angle_deg: float, width_mm: float, dash_mm: float,
                         gap_mm: float):
    """A stroke made of short dark segments (like a pen trace drawn as boxes in Gazebo)."""
    p0 = np.asarray(p0_mm, dtype=float)
    a = math.radians(angle_deg)
    u = np.array([math.cos(a), math.sin(a)])
    n = np.array([-u[1], u[0]])

    def fn(xy):
        along = (xy - p0) @ u
        on = np.mod(along, dash_mm + gap_mm) < dash_mm
        return ((np.abs((xy - p0) @ n) <= width_mm / 2) & on).astype(float)
    return fn
