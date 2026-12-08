"""Tests for the ink line detector (VS-3) on rendered camera frames.

Claude-written (2026-11-20). Frames are rendered through the same kind of
homography the calibration produces (QVGA, ~0.29 mm/px), with uneven
lighting, blur and noise. The errors are printed (pytest -s) and recorded in
VERIFICATION.md.
"""

import math

import numpy as np
import pytest

from perception_lib.homography import pinhole_down_homography
from perception_lib.line_detect import LineDetectConfig, detect_line
from synthetic import dashed_line_darkness, line_darkness, render_floor

W, H_PX = 320, 240
CAM_FROM_PEN = (-40.0, 0.0)        # placeholder offsets: camera 4 cm behind the pen


def camera_H(yaw_deg=0.0, tilt=0.0):
    H = pinhole_down_homography(W, H_PX, 60.0, 0.08, *CAM_FROM_PEN, yaw_deg)
    if tilt:
        H = H @ np.array([[1, 0, 0], [0, 1, 0], [tilt * 1e-4, tilt * 2e-4, 1.0]])
        H = H / H[2, 2]
    return H


def expected(y0, angle_deg, H=None):
    """Offset of the stroke through (cam_x, y0) at angle vs the x axis, measured at
    the stroke point nearest the camera center (the detector's reference)."""
    from perception_lib.homography import apply
    ref = np.asarray(CAM_FROM_PEN) if H is None else apply(H, [[(W - 1) / 2, (H_PX - 1) / 2]])[0]
    a = math.radians(angle_deg)
    u = np.array([math.cos(a), math.sin(a)])
    p = np.array([CAM_FROM_PEN[0], y0])
    q = p + ((ref - p) @ u) * u
    return float(q[1])


CASES = [(y0, ang) for y0 in (-15.0, -6.0, 0.0, 2.5, 11.0) for ang in (-10.0, -3.0, 0.0, 4.0, 8.0)]


@pytest.mark.parametrize("tilt", [0.0, 3.0])
def test_offset_and_angle_accuracy_with_noise_and_blur(tilt):
    H = camera_H(yaw_deg=2.0, tilt=tilt)
    off_err, ang_err = [], []
    for k, (y0, ang) in enumerate(CASES):
        img = render_floor(H, W, H_PX, line_darkness((CAM_FROM_PEN[0], y0), ang, 1.2),
                           gradient=0.35, blur_px=3, noise=8.0, seed=k)
        r = detect_line(img, H)
        assert r.present, (y0, ang, r.reason)
        off_err.append(r.offset_mm - expected(y0, ang, H))
        ang_err.append(r.angle_deg - ang)
    off_err, ang_err = np.abs(off_err), np.abs(ang_err)
    print(f"\n[tilt {tilt}] {len(CASES)} frames, 1.2 mm stroke, noise 8, blur 3: "
          f"offset error mean {off_err.mean():.3f} max {off_err.max():.3f} mm; "
          f"angle error mean {ang_err.mean():.3f} max {ang_err.max():.3f} deg")
    assert off_err.max() < 0.5
    assert ang_err.max() < 1.0


def test_sim_style_dashed_dark_trace_on_grey_floor():
    H = camera_H()
    errs = []
    for k, (y0, ang) in enumerate([(-8.0, 0.0), (4.0, 5.0), (10.0, -6.0)]):
        fn = dashed_line_darkness((CAM_FROM_PEN[0], y0), ang, 6.0, dash_mm=10.0, gap_mm=1.5)
        img = render_floor(H, W, H_PX, fn, paper=120.0, ink=15.0, blur_px=3, noise=5.0, seed=k)
        r = detect_line(img, H)
        assert r.present, r.reason
        errs.append(abs(r.offset_mm - expected(y0, ang, H)))
    print(f"\nsim-style 6 mm dashed trace on grey floor: max offset error {max(errs):.3f} mm")
    assert max(errs) < 0.5


def test_no_line_and_dark_patch_are_not_lines():
    H = camera_H()
    blank = render_floor(H, W, H_PX, lambda xy: np.zeros(len(xy)), gradient=0.4, noise=8.0)
    assert not detect_line(blank, H).present

    def patch(xy):           # a 40 x 40 mm shadow / dark object
        return ((np.abs(xy[:, 0] + 40) < 20) & (np.abs(xy[:, 1]) < 20)).astype(float)
    r = detect_line(render_floor(H, W, H_PX, patch, noise=5.0), H)
    assert not r.present, r


def test_too_dark_image():
    img = np.full((H_PX, W), 10, dtype=np.uint8)
    r = detect_line(img, camera_H())
    assert not r.present and r.reason == "image too dark"


def test_offset_relative_to_a_planned_line_and_rgb_input():
    H = camera_H()
    # Planned line in the pen frame at +5 deg through the pen tip; ink 3 mm to its left.
    a = math.radians(5.0)
    d = np.array([math.cos(a), math.sin(a)])
    n = np.array([-d[1], d[0]])
    ink_p0 = 3.0 * n
    fn = line_darkness(ink_p0, 5.0, 1.0)
    img = render_floor(H, W, H_PX, fn, noise=4.0)
    rgb = np.repeat(img[..., None], 3, axis=2)
    r = detect_line(rgb, H, planned=(np.zeros(2), d))
    assert r.present
    assert r.offset_mm == pytest.approx(3.0, abs=0.3)
    assert r.angle_deg == pytest.approx(0.0, abs=0.5)


def test_crossing_old_line_does_not_win_over_planned_one():
    H = camera_H()
    new = line_darkness((CAM_FROM_PEN[0], 2.0), 0.0, 1.2)
    old = line_darkness((CAM_FROM_PEN[0], 0.0), 90.0, 1.2)     # a crossing line already drawn
    img = render_floor(H, W, H_PX, lambda xy: np.maximum(new(xy), old(xy)), noise=5.0)
    r = detect_line(img, H, planned=(np.zeros(2), np.array([1.0, 0.0])))
    assert r.present and r.offset_mm == pytest.approx(2.0, abs=0.4)
    assert abs(r.angle_deg) < 1.0


def test_harsh_frames_thin_stroke_heavy_noise():
    H = camera_H(yaw_deg=-3.0, tilt=2.0)
    errs, angs, found = [], [], 0
    for k, (y0, ang) in enumerate(CASES):
        img = render_floor(H, W, H_PX, line_darkness((CAM_FROM_PEN[0], y0), ang, 0.6),
                           paper=200.0, ink=70.0, gradient=0.5, blur_px=5, noise=20.0, seed=100 + k)
        r = detect_line(img, H)
        if r.present:
            found += 1
            errs.append(abs(r.offset_mm - expected(y0, ang, H)))
            angs.append(abs(r.angle_deg - ang))
    print(f"\nharsh (0.6 mm faint stroke, noise 20, blur 5, 50 % light falloff): found "
          f"{found}/{len(CASES)}; offset error max {max(errs):.3f} mm, angle max {max(angs):.3f} deg")
    assert found >= 0.9 * len(CASES)
    assert max(errs) < 1.0 and max(angs) < 2.0


def test_ink_fill_solid_dashed_and_blank():
    """Ink fill (Claude, 2026-11-30): the share of the line's visible stretch that has ink.
    'present' is true for every one of these strokes; only the fill tells them apart."""
    H = camera_H()
    solid = detect_line(render_floor(H, W, H_PX, line_darkness((CAM_FROM_PEN[0], 2.0), 3.0, 1.5),
                                     gradient=0.3, blur_px=3, noise=6.0, seed=1), H)
    assert solid.present and solid.fill > 0.95, solid
    assert solid.visible_mm > 20.0
    got = []
    for k, (dash, gap) in enumerate([(10.0, 10.0), (15.0, 5.0), (5.0, 15.0)]):
        fn = dashed_line_darkness((CAM_FROM_PEN[0], -3.0), 0.0, 1.5, dash_mm=dash, gap_mm=gap)
        r = detect_line(render_floor(H, W, H_PX, fn, gradient=0.3, blur_px=3, noise=6.0, seed=k), H)
        assert r.present, r.reason
        got.append((dash, gap, round(r.fill, 3)))
        assert r.fill == pytest.approx(dash / (dash + gap), abs=0.12), got
    print(f"\nink fill of dashed strokes (dash mm, gap mm, fill): {got}; solid {solid.fill:.3f}")
    blank = detect_line(render_floor(H, W, H_PX, lambda xy: np.zeros(len(xy)), noise=6.0), H)
    assert not blank.present and blank.fill == 0.0


def test_crossing_line_in_a_narrow_view():
    """The car's view is 42 mm wide and 31 mm long, so a line across it has more pixels than
    the new stroke along it (Claude, 2026-11-30). The fit must still take the stroke, and a
    crossing line alone must not count as the stroke."""
    Hn = pinhole_down_homography(W, H_PX, 60.0, 0.036, *CAM_FROM_PEN, 0.0)     # about 0.13 mm/px
    new = line_darkness((CAM_FROM_PEN[0], 1.0), 2.0, 1.7)
    old = line_darkness((CAM_FROM_PEN[0] + 4.0, 0.0), 90.0, 1.7)
    both = render_floor(Hn, W, H_PX, lambda xy: np.maximum(new(xy), old(xy)), noise=5.0)
    r = detect_line(both, Hn)
    assert r.present and abs(r.angle_deg - 2.0) < 1.5, r
    assert r.fill > 0.9
    alone = detect_line(render_floor(Hn, W, H_PX, old, noise=5.0), Hn)
    assert not alone.present, alone
    assert alone.fill < 0.2
    free = LineDetectConfig(max_angle_deg=0.0)                                 # the old behaviour
    assert abs(abs(detect_line(render_floor(Hn, W, H_PX, old, noise=5.0), Hn, free).angle_deg) - 90.0) < 2.0
