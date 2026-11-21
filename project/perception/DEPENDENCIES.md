# W4 dependencies

Claude-written (2026-11-20). Nothing new is needed in the shared image. Everything
runs on what `rosa-ws-ros2:latest` already has: ROS 2 Humble with rclpy,
sensor_msgs, nav_msgs and std_msgs; numpy 2.2.6, Pillow 12.3, PyYAML 6.0.1;
and apt pytest 6.2.5.

- Not used on purpose: OpenCV and cv_bridge. cv_bridge from apt is built for
  numpy 1 and the image has numpy 2. The homography, the blob detection and
  the line fit are written in numpy instead.
- Tests: run with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`. The image's pip-installed
  anyio pytest plugin needs a newer pytest than the apt one. A fix for W2,
  if wanted (optional): `pip install "pytest>=7"`.
- Firmware: PlatformIO with the pioarduino platform (Espressif Arduino core 3.x),
  on the host, not in the container. It is used by the operator only.
