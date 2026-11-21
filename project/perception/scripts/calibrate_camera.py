#!/usr/bin/env python3
"""Calibrate the downward camera to the floor from one frame of the target (VS-2).

Claude-written (2026-11-20). Computes the pixel -> pen-frame homography, the
mm per pixel, and the camera footprint center's offset from the pen tip, and
writes project/perception/config/camera_down.yaml. The operator procedure is
in ../README.md ("Camera calibration").

    python3 calibrate_camera.py --image frame.jpg
    python3 calibrate_camera.py --url http://CAMERA_IP/capture?flash=1
    python3 calibrate_camera.py --default      # ideal-pinhole placeholder (calibrated: false)
    python3 calibrate_camera.py --default --out ../config/camera_down_sim.yaml   # Gazebo camera
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import math
import sys
import urllib.request
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception_lib.calib_target import TargetSpec, calibrate  # noqa: E402
from perception_lib.homography import (DEFAULT_CONFIG, pinhole_down_homography,  # noqa: E402
                                       save_config)
from perception_lib.mjpeg import decode_jpeg  # noqa: E402
from perception_lib.offsets import load_offsets  # noqa: E402

HERE = Path(__file__).resolve().parents[1]
DEFAULT_SPEC = HERE / "config" / "target" / "camera_target.json"


def load_image(a) -> np.ndarray:
    if a.url:
        with urllib.request.urlopen(a.url, timeout=5) as r:     # operator's camera, LAN only
            return decode_jpeg(r.read(), gray=True)
    from PIL import Image
    return np.asarray(Image.open(a.image).convert("L"))


def write_default(a, off) -> None:
    """Ideal camera straight down at the CAD camera position, image top = robot front.

    Size, field of view and height come from cad_offsets.yaml (camera_down),
    unless given on the command line. Also the exact config for the sim camera.
    """
    cam = off.camera
    width = a.width or int(cam["width"])
    height = a.height or int(cam["height"])
    hfov = a.hfov or math.degrees(cam["horizontal_fov"])
    h_m = a.cam_height or cam["height_above_floor"]
    cam_x = 1000.0 * (off.camera_down.x - off.pen_tip.x)
    cam_y = 1000.0 * (off.camera_down.y - off.pen_tip.y)
    H = pinhole_down_homography(width, height, hfov, h_m, cam_x, cam_y)
    data = save_config(a.out, H, width, height, (off.pen_tip.x, off.pen_tip.y), False,
                       {"source": f"ideal pinhole {width}x{height}, hfov {hfov:.2f} deg, "
                                  f"{h_m:.4f} m above the floor, offsets from {off.source}"})
    print(json.dumps({k: data[k] for k in ("mm_per_px", "camera_center_from_pen_mm")}))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--image", help="a saved frame of the target")
    src.add_argument("--url", help="grab one frame, e.g. http://CAMERA_IP/capture?flash=1")
    src.add_argument("--default", action="store_true", help="write the uncalibrated placeholder")
    ap.add_argument("--spec", default=str(DEFAULT_SPEC), help="camera_target.json from make_target.py")
    ap.add_argument("--out", default=str(DEFAULT_CONFIG))
    ap.add_argument("--width", type=int, default=0, help="--default: image width (0 = CAD yaml)")
    ap.add_argument("--height", type=int, default=0, help="--default: image height (0 = CAD yaml)")
    ap.add_argument("--hfov", type=float, default=0.0, help="--default: degrees (0 = CAD yaml)")
    ap.add_argument("--cam-height", type=float, default=0.0,
                    help="--default: lens height above the floor, m (0 = CAD yaml)")
    ap.add_argument("--max-rms-mm", type=float, default=0.5, help="refuse a worse fit")
    a = ap.parse_args()
    off = load_offsets()
    if a.default:
        write_default(a, off)
        return

    spec = TargetSpec(**json.loads(Path(a.spec).read_text())) if Path(a.spec).is_file() \
        else TargetSpec()
    img = load_image(a)
    res = calibrate(img, spec)
    h, w = img.shape[:2]
    print(f"dots found: { {k: (round(u, 1), round(v, 1)) for k, (u, v) in res.pixels.items()} }")
    print(f"fit error: rms {res.rms_mm:.3f} mm, worst {res.max_err_mm:.3f} mm; "
          f"target forward is {res.target_yaw_deg:.1f} deg from image-up")
    if res.rms_mm > a.max_rms_mm:
        sys.exit(f"fit error {res.rms_mm:.2f} mm is above {a.max_rms_mm} mm: target not flat, "
                 "blurred or a dot misdetected. Not saved.")
    data = save_config(a.out, res.H_pen, w, h, (off.pen_tip.x, off.pen_tip.y), True, {
        "date": dt.date.today().isoformat(),
        "source": a.image or a.url,
        "fit_rms_mm": round(res.rms_mm, 4),
        "fit_max_mm": round(res.max_err_mm, 4),
        "target_yaw_in_image_deg": round(res.target_yaw_deg, 2),
        "target": spec.to_dict(),
    })
    print(f"mm per px {data['mm_per_px']}; camera center from pen tip "
          f"{data['camera_center_from_pen_mm']} mm; wrote {a.out}")


if __name__ == "__main__":
    main()
