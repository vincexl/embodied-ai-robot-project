"""Tests for the camera calibration target and homography fit (VS-2).

Claude-written (2026-11-20). A camera frame of the target is rendered through
a known, slightly rotated and perspective homography (and once mirrored); the
calibration must recover the floor mapping, the mm per pixel and the camera
center's offset from the pen tip.
"""

import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from perception_lib.calib_target import TargetSpec, calibrate, target_darkness
from perception_lib.homography import (apply, fit_homography, load_config,
                                       local_scale_mm_per_px, pinhole_down_homography,
                                       save_config)
from synthetic import render_floor

W, H_PX = 320, 240
SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


def true_H(yaw_deg=6.0, mirror=False, tilt=True):
    H = pinhole_down_homography(W, H_PX, 60.0, 0.08, -41.5, 1.8, yaw_deg)
    if tilt:
        H = H @ np.array([[1, 0, 0], [0, 1, 0], [2e-4, -3e-4, 1.0]])
    if mirror:
        H = H @ np.array([[-1.0, 0, W - 1], [0, 1, 0], [0, 0, 1]])
    return H / H[2, 2]


def render_target(H_pen, spec, noise=6.0, seed=0):
    shift = np.array([spec.crosshair_x_mm, spec.crosshair_y_mm])
    return render_floor(H_pen, W, H_PX, lambda xy: target_darkness(spec, xy + shift),
                        gradient=0.3, blur_px=3, noise=noise, seed=seed)


def test_fit_homography_exact():
    H = true_H()
    src = np.random.default_rng(0).uniform(0, 300, (8, 2))
    H2 = fit_homography(src, apply(H, src))
    assert np.allclose(H2, H, atol=1e-6)


@pytest.mark.parametrize("mirror", [False, True])
def test_calibration_recovers_floor_mapping(mirror):
    spec = TargetSpec()
    Ht = true_H(mirror=mirror)
    res = calibrate(render_target(Ht, spec), spec)
    grid = np.array([[u, v] for u in range(0, W, 20) for v in range(0, H_PX, 20)], float)
    err = np.hypot(*(apply(res.H_pen, grid) - apply(Ht, grid)).T)
    c = [(W - 1) / 2, (H_PX - 1) / 2]
    center_err = np.hypot(*(apply(res.H_pen, [c]) - apply(Ht, [c]))[0])
    s_true = local_scale_mm_per_px(Ht, *c)[2]
    s_fit = local_scale_mm_per_px(res.H_pen, *c)[2]
    print(f"\n[mirror={mirror}] fit rms {res.rms_mm:.3f} mm; floor error over the frame: "
          f"mean {err.mean():.3f}, max {err.max():.3f} mm; camera center offset error "
          f"{center_err:.3f} mm; mm/px {s_fit:.4f} vs true {s_true:.4f}")
    assert err.max() < 0.6
    assert center_err < 0.3
    assert s_fit == pytest.approx(s_true, rel=0.01)


def test_target_not_found_raises():
    blank = np.full((H_PX, W), 220, dtype=np.uint8)
    with pytest.raises(ValueError):
        calibrate(blank, TargetSpec())


def test_config_roundtrip(tmp_path):
    H = true_H(tilt=False)
    data = save_config(tmp_path / "c.yaml", H, W, H_PX, (-0.08, 0.0), True)
    assert data["camera_center_from_pen_mm"] == pytest.approx([-41.5, 1.8], abs=0.01)
    assert data["camera_center_in_base_m"] == pytest.approx([-0.1215, 0.0018], abs=1e-4)
    back = load_config(tmp_path / "c.yaml")
    assert np.allclose(back["H"], H / H[2, 2], atol=1e-6)


def test_scripts_make_target_and_calibrate_from_png(tmp_path):
    """End to end: the target generator and the CLI calibration on a rendered frame."""
    out = tmp_path / "target"
    subprocess.run([sys.executable, str(SCRIPTS / "make_target.py"), "--out", str(out),
                    "--dpi", "150", "--crosshair-x", "40", "--square", "30"], check=True)
    assert (out / "camera_target.pdf").stat().st_size > 1000
    spec = TargetSpec(**json.loads((out / "camera_target.json").read_text()))
    from PIL import Image
    frame = tmp_path / "frame.png"
    Image.fromarray(render_target(true_H(), spec)).save(frame)
    cfg = tmp_path / "camera_down.yaml"
    subprocess.run([sys.executable, str(SCRIPTS / "calibrate_camera.py"), "--image", str(frame),
                    "--spec", str(out / "camera_target.json"), "--out", str(cfg)], check=True)
    data = load_config(cfg)
    assert data["calibrated"] is True
    assert data["camera_center_from_pen_mm"] == pytest.approx([-41.5, 1.8], abs=0.5)


def test_end_to_end_line_offset_with_fitted_calibration():
    """Calibrate on a target frame, then measure lines drawn through the true camera."""
    from perception_lib.line_detect import detect_line
    from synthetic import line_darkness
    spec = TargetSpec()
    Ht = true_H()
    res = calibrate(render_target(Ht, spec, seed=5), spec)
    errs = []
    for k, y0 in enumerate((-12.0, -4.0, 0.0, 5.0, 14.0)):
        img = render_floor(Ht, W, H_PX, line_darkness((-40.0, y0), 0.0, 1.0),
                           gradient=0.3, blur_px=3, noise=8.0, seed=k)
        r = detect_line(img, res.H_pen)
        assert r.present
        errs.append(abs(r.offset_mm - y0))
    print(f"\nend to end (fitted H, true camera): max offset error {max(errs):.3f} mm")
    assert max(errs) < 0.5


def test_cad_camera_geometry_target_and_line():
    """The real CAD camera: 47 mm above the floor, 124 mm behind the pen, QVGA ~60 deg.

    The target from make_target.py's defaults (square scaled to the small view)
    must be found, and a line must be measured, through that camera.
    """
    import math
    from perception_lib.line_detect import detect_line
    from perception_lib.offsets import load_offsets
    from synthetic import line_darkness
    off = load_offsets()
    cam = off.camera
    cam_x = 1000 * (off.camera_down.x - off.pen_tip.x)
    Hc = pinhole_down_homography(cam["width"], cam["height"], math.degrees(cam["horizontal_fov"]),
                                 cam["height_above_floor"], cam_x, 0.0, 3.0)
    Hc = Hc @ np.array([[1, 0, 0], [0, 1, 0], [1e-4, -1e-4, 1.0]])
    w, h = cam["width"], cam["height"]
    short = 2000 * cam["height_above_floor"] * math.tan(cam["horizontal_fov"] / 2) * h / w
    spec = TargetSpec.scaled(float(math.floor(0.45 * short)), -cam_x, 0.0)
    shift = np.array([spec.crosshair_x_mm, 0.0])
    img = render_floor(Hc, w, h, lambda xy: target_darkness(spec, xy + shift),
                       gradient=0.3, blur_px=3, noise=6.0)
    res = calibrate(img, spec)
    grid = np.array([[u, v] for u in range(0, w, 20) for v in range(0, h, 20)], float)
    err = np.hypot(*(apply(res.H_pen, grid) - apply(Hc, grid)).T)
    errs = []
    for k, y0 in enumerate((-8.0, 0.0, 6.0)):
        frame = render_floor(Hc, w, h, line_darkness((cam_x, y0), 0.0, 1.0),
                             gradient=0.3, blur_px=3, noise=8.0, seed=k)
        r = detect_line(frame, res.H_pen)
        assert r.present
        errs.append(abs(r.offset_mm - y0))
    print(f"\nCAD camera ({cam['height_above_floor'] * 1000:.1f} mm high, square "
          f"{spec.square_mm} mm, {local_scale_mm_per_px(Hc, w / 2, h / 2)[2]:.3f} mm/px): "
          f"floor error max {err.max():.3f} mm; line offset error max {max(errs):.3f} mm")
    assert err.max() < 0.5 and max(errs) < 0.5
