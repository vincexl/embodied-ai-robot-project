#!/usr/bin/env python3
"""ROS 2 node: the downward camera's live picture as a file a browser window can show.

Claude-written (2026-11-30) for the demo video: the screen recording shows what the camera
under the car sees while it drives.

It reads /camera/down/image, the same pictures the line check reads, so it puts no extra load
on the camera or on the car's Wi-Fi (the camera's own video stream stalls the car's data).
Every new picture is enlarged, gets a caption bar (pen up or down, whether the line check
sees a line, the time) and two small ticks where the pen's line runs, and is written to
<out_dir>/view.jpg. <out_dir>/camera_view.html shows that file and reloads it; the node writes
the page too. The folder is inside the repository, which Windows sees as well, so the page is
opened from Windows as a file: the robot container has no port that Windows can reach.

    ros2 launch .../perception.launch.py ... camera_view:=true
    then open  C:/Users/<you>/dev/rosa-ws/log/camera_view/camera_view.html  (arrange_screen.ps1 does)

Subscribes  /camera/down/image    sensor_msgs/Image (mono8 or rgb8)
            /pico/drive/status    std_msgs/Int32MultiArray [.., .., pen_state, ..]
            /line_check/detail    std_msgs/String (JSON)
Parameters  out_dir   /workspace/log/camera_view  (log/ is git-ignored)
            width     512   picture width on screen, px (4:3)
            stale_s   1.5   older than this: the picture is marked as not live
            even_light  true  divide each picture by the blank-paper reference of the camera
                              calibration, as the line check does: the lamp under the car
                              lights the paper unevenly, and without this the picture has a
                              bright patch and dark corners. false = the picture as taken.
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32MultiArray, String

PEN_NAMES = {0: "pen up", 1: "PEN DOWN", 2: "pen moving", 3: "pen homing", 4: "pen not homed", 5: "PEN FAULT"}

PAGE = Path(__file__).with_name("camera_view.html")      # shows view.jpg and reloads it


def load_font(size: int):
    for name in ("DejaVuSans-Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def calibration(default_col: float = 0.5):
    """(where the pen's own line runs across the picture, as a share of its width; the
    blank-paper reference picture or None), from the camera calibration if there is one."""
    try:
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from perception_lib.homography import load_config, load_flat_field
        cal = load_config(None)
        col = float(cal.get("pen_line_column_px", default_col * 320)) / float(cal.get("image_width", 320))
        return col, load_flat_field(cal, None)
    except Exception:
        return default_col, None


def even_out(gray: np.ndarray, flat: np.ndarray | None) -> np.ndarray:
    """The picture divided by the blank-paper reference: paper comes out an even light grey."""
    if flat is None or gray.ndim != 2 or flat.shape != gray.shape:
        return gray
    out = gray.astype(float) / np.maximum(flat.astype(float), 8.0) * 205.0
    return np.clip(out, 0, 255).astype(np.uint8)


def compose(gray_or_rgb: np.ndarray, width: int, pen_state: int | None, line_seen: bool | None,
            age_s: float, stale_s: float, pen_col: float, fonts) -> PILImage.Image:
    """The picture for the screen: enlarged, with the caption bar and the pen-line ticks."""
    font, small = fonts
    height = int(round(width * 3 / 4))
    src = PILImage.fromarray(gray_or_rgb).convert("RGB").resize((width, height), PILImage.BILINEAR)
    bar = 30
    out = PILImage.new("RGB", (width, height + bar), (0, 0, 0))
    out.paste(src, (0, 0))
    d = ImageDraw.Draw(out)
    x = int(round(pen_col * width))
    for y0, y1 in ((0, 10), (height - 10, height)):           # where the pen's line runs
        d.line([(x, y0), (x, y1)], fill=(255, 210, 0), width=2)
    d.text((8, 6), "front of the car", font=small, fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    live = age_s <= stale_s
    if not live:
        text = f"no new picture for {age_s:.0f} s"
        w = d.textlength(text, font=font)
        d.rectangle([(width - w) / 2 - 10, height / 2 - 18, (width + w) / 2 + 10, height / 2 + 18], fill=(0, 0, 0))
        d.text(((width - w) / 2, height / 2 - 11), text, font=font, fill=(255, 90, 90))
    y = height + 6
    pen = PEN_NAMES.get(pen_state, "pen ?")
    d.text((8, y), pen, font=font, fill=(255, 80, 80) if pen_state in (1, 5) else (200, 200, 200))
    if line_seen is not None:
        mid = "line in view" if line_seen else "no line in view"
        w = d.textlength(mid, font=font)
        d.text(((width - w) / 2, y), mid, font=font, fill=(120, 230, 120) if line_seen else (150, 150, 150))
    right = ("LIVE  " if live else "") + time.strftime("%H:%M:%S", time.gmtime()) + " UTC"
    w = d.textlength(right, font=font)
    d.text((width - w - 8, y), right, font=font, fill=(200, 200, 200))
    return out


class CameraView(Node):
    def __init__(self) -> None:
        super().__init__("camera_view")
        self.out_dir = Path(self.declare_parameter("out_dir", "/workspace/log/camera_view").value)
        self.width = int(self.declare_parameter("width", 512).value)
        self.stale_s = float(self.declare_parameter("stale_s", 1.5).value)
        even = bool(self.declare_parameter("even_light", True).value)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        (self.out_dir / "camera_view.html").write_text(PAGE.read_text(encoding="utf-8"), encoding="utf-8")
        self.fonts = (load_font(15), load_font(12))
        self.pen_col, flat = calibration()
        self.flat = flat if even else None
        self.frame: np.ndarray | None = None
        self.frame_t = 0.0
        self.pen_state: int | None = None
        self.line_seen: bool | None = None
        self.detail_t = 0.0
        self.written = 0
        self.create_subscription(Image, "/camera/down/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray, "/pico/drive/status", self.on_status, qos_profile_sensor_data)
        self.create_subscription(String, "/line_check/detail", self.on_detail, 10)
        self.create_timer(1.0, self.heartbeat)
        self.write_note("waiting for the camera under the car")
        self.get_logger().info(f"camera view: {self.out_dir / 'camera_view.html'} "
                               "(on Windows: <repo>\\log\\camera_view\\camera_view.html)")

    def on_status(self, msg: Int32MultiArray) -> None:
        if len(msg.data) >= 3:
            self.pen_state = int(msg.data[2])

    def on_detail(self, msg: String) -> None:
        try:
            self.line_seen = bool(json.loads(msg.data).get("present"))
            self.detail_t = time.monotonic()
        except ValueError:
            pass

    def on_image(self, msg: Image) -> None:
        channels = 3 if msg.encoding in ("rgb8", "bgr8") else 1
        a = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        a = a[:, :msg.width * channels]
        if channels == 3:
            a = a.reshape(msg.height, msg.width, 3)
            if msg.encoding == "bgr8":
                a = a[:, :, ::-1]
        self.frame, self.frame_t = a.copy(), time.monotonic()
        self.write()

    def heartbeat(self) -> None:
        """Without new pictures the file is still rewritten once a second, marked as not live."""
        if self.frame is not None and time.monotonic() - self.frame_t > self.stale_s:
            self.write()

    def write_note(self, text: str) -> None:
        """A dark picture with one line of text, for when there is nothing to show."""
        height = int(round(self.width * 3 / 4)) + 30
        img = PILImage.new("RGB", (self.width, height), (24, 24, 24))
        d = ImageDraw.Draw(img)
        w = d.textlength(text, font=self.fonts[0])
        d.text(((self.width - w) / 2, height / 2 - 10), text, font=self.fonts[0], fill=(170, 170, 170))
        try:
            img.save(self.out_dir / "view_new.jpg", "JPEG", quality=88)
            os.replace(self.out_dir / "view_new.jpg", self.out_dir / "view.jpg")
        except OSError:
            pass

    def write(self) -> None:
        now = time.monotonic()
        seen = self.line_seen if now - self.detail_t < 2.0 else None
        img = compose(even_out(self.frame, self.flat), self.width, self.pen_state, seen,
                      now - self.frame_t, self.stale_s, self.pen_col, self.fonts)
        tmp = self.out_dir / "view_new.jpg"
        try:
            img.save(tmp, "JPEG", quality=88)
            os.replace(tmp, self.out_dir / "view.jpg")
            self.written += 1
        except OSError:
            pass            # the browser was reading the file at that moment: the next one will do


def main() -> None:
    rclpy.init()
    node = CameraView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write_note("camera view stopped")      # so the window does not go on saying LIVE
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
