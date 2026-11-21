# Downward ESP32-CAM firmware (VS-1)

Claude-written (2026-11-20). This is a copy of the Module 8 photo server
(`module-8-sensor-fusion/firmware/esp32cam_camera`, which is outside git), changed
for the line check:

| | Module 8 | This version |
|---|---|---|
| Frames | `/capture`: one JPEG per HTTP request, 640 x 480 | `:81/stream`: MJPEG, 320 x 240 (QVGA); `/capture` kept |
| Color | color | sensor grayscale effect (smaller JPEG files; the detector uses brightness only) |
| Light | flash on or off per photo | `/led?duty=0..255`: PWM brightness that stays set |
| Timing | none | `X-Timestamp-Ms` (ESP32 `millis()`) on each stream part |

## Stream or polling?

None of these numbers has been measured on the car.

- **Polling `/capture`**: each photo opens a new TCP connection, drops the
  buffered frame, and waits for a fresh one. I estimate 5–10 photos/s at QVGA
  over Wi-Fi, with uneven gaps. At the drawing speed (0.05 m/s) that is one
  frame every 0.5–1 cm. It would just about work for VS-4 (a 5 cm gap is still
  5 or more frames), but there is little to spare.
- **MJPEG `/stream`**: the connection stays open, and `CAMERA_GRAB_LATEST` sends
  the newest frame. I estimate 15–25 frames/s at QVGA, quality 12 (about 4–8 KB
  per frame), with lower and steadier latency.

**Decision:** use `/stream`. The ROS node (`project/perception/scripts/camera_down_node.py`)
still reads `/capture` (`-p url:=http://CAMERA_IP/capture`) as a fallback, and with
the unchanged Module 8 firmware.

## Build and flash (operator)

The team rules say no agent flashes firmware. The operator does this:

1. Copy `wifi_config.example.h` to `wifi_config.h` and fill in your 2.4 GHz network.
   `wifi_config.h` is git-ignored. Never commit it.
2. Put the ESP32-CAM on the ESP32-CAM-MB USB programmer.
3. VS Code with PlatformIO: open this folder, then **Upload**. From the command line:
   `pio run -t upload`. With the Arduino IDE, pick the board "AI Thinker ESP32-CAM"
   (Espressif Arduino core 3.x).
4. Open the serial monitor at 115200. It prints `Stream: http://IP:81/stream`.
5. Open `http://IP/` in a browser to check aim and focus. Set the LED with the
   slider (or `http://IP/led?duty=40`) until the paper looks white and not
   burned out. The LED setting is lost on reboot. To keep it, set
   `LED_DUTY_AT_BOOT`.
6. Check the frame rate. The serial monitor prints it every 10 s. On the ROS
   side, `camera_down_node.py` logs frames/s every 10 s. Write both numbers in
   `project/perception/VERIFICATION.md` (VS-1).

To change the image size or orientation, edit `CAMERA_FRAME_SIZE`, `CAMERA_VFLIP` and
`CAMERA_HMIRROR` at the top of the sketch. If you change the frame size after
calibration, the line-check node scales the homography for you. Still, calibrate
again at the size you use.

## Mounting

W2's CAD (`project/sim/robot/cad_offsets.yaml`) puts the camera tray 39.6 mm
ahead of the axle and the lens about 47 mm above the paper, looking straight
down, 124 mm behind the pen tip (the pen is at +163.5 mm). Put the top of the
image toward the robot's front. At 47 mm with the standard lens (about 60
degrees across), the view on the floor is about 55 x 41 mm, at 0.17 mm per pixel.
The stock lens may not focus that close: check the preview, and turn the lens
or fit a close-focus lens if the paper is blurred. The calibration (VS-2)
measures the real mounting, so these numbers are only a guide.

## Build status

Not compiled yet. On 2026-11-20 a compile-only `pio run` was tried on a scratch
copy, using the placeholder `wifi_config.h`. It stopped before compiling: the
host's PlatformIO could not install the pioarduino platform's Python
dependencies ("Failed to install Python dependencies into penv"). This is
probably the same HTTPS-intercepting certificate problem that the course
machine has with uv and pip. The first `pio run` on a working PlatformIO is
therefore also the first compile. If it fails, compare the code with the
Module 8 sketch: only the stream handler, the LED (core 3 `ledcAttach` /
`ledcWrite`) and the status JSON are new.
