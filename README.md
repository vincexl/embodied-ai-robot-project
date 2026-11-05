# rosa-ws — semester ROS 2 / ROSA workspace

Class project code for **EN.665.715 Embodied Agentic AI for Robotic Control**
(Fall 2026), by Xiaolei (Vincent) Hu.

**Project:** a ROSA agent, running on a local Ollama model, that commands a
Pico 2 W robot car only through a self-built control interface: calibrated
wheel odometry fused with the BNO055 IMU, with an RPLIDAR C1 as an independent
measuring instrument for evaluating where the car really went.

Shared environment built once in Module 2 and reused by every later module.

> **Secrets:** every firmware folder ships a `wifi_config.example.h`. Copy it to
> `wifi_config.h` and fill in your 2.4 GHz network; `wifi_config.h` is
> git-ignored. Generated folders (`build/`, `install/`, `log/`, `.pio/`,
> micro-ROS builder output and `libmicroros/`) are not in the repository either;
> rebuild `libmicroros/` with `micro-ros-builder/build-library.sh` (Module 4).

This folder is bind-mounted into the container at `/workspace`, so edits on the
host appear inside Docker instantly — no rebuild needed for `.py` changes.
Rebuild only when the `Dockerfile` changes.

## Layout

```
rosa-ws/
  Dockerfile           ROS 2 Humble + rclpy + ROSA + LangChain
  docker-compose.yml   service ros2, container rosa-ros2, mounts . -> /workspace
  .dockerignore
  module02/            Ollama & ROS2 & ROSA Setup Lab + Discussion 2 tools
  module04/            Pico 2 W + micro-ROS LED lab, ROSA tools, micro-ROS library builder
  module-5-imu-tilt-control/   BNO055 tilt control over micro-ROS, ROSA agent
  module-6-gazebo-sim/ Gazebo simulation, URDF, sim-to-real bridge
  module-7-kinematics-control/ wheel odometry, calibration (CALIBRATION.md), PID, firmware
  module-7-later-steps/ follow-up odometry and PID firmware
  module-8-sensor-fusion/      odometry + IMU fusion, depth and vision agents,
                       eval/ (trials, gold tool calls, judge, metrics), firmware
  maps/                robot maps; factory_floor/ = DWG master + DXF export read
                       by the floorplan MCP server, asbuilt/ = robot-written output
  project/             course-project firmware (Pico SDK 2.3.1, built on Windows)
    pico2w_lidar_bridge/  lidar on Pico UART0 (GP0/GP1) <-> Wi-Fi TCP port 20108;
                       logs and the Pico's IP address on USB serial. Tested with the
                       C1 on Nov 3, 2026. wifi_config.h holds the SSID/password.
  ros2_ws/             colcon workspace for ROS 2 packages (build/install/log are generated)
    src/my_rplidar/    own ROS 2 lidar node on the Slamtec SDK (in progress)
    src/rplidar_ros/   Slamtec RPLIDAR node, ros2 branch (git submodule;
                       C1: 460800 baud, Standard mode)
    tools/scan_probe.py   logs scans for the lidar experiments
    tools/serial_tcp_bridge.ps1   bench only: USB lidar on COMx -> 127.0.0.1:20108
                       (tcp_ip:=192.168.65.254 from the container)
```

Lidar path on the robot: **RPLIDAR C1 -> Pico 2 W (UART0) -> Wi-Fi -> host**.
The Pico forwards raw bytes; the host runs the Slamtec SDK and the ROS 2 node
with `channel_type:=tcp`. Guide with screenshots:
`dev/Courses/EN.665.715…/Project/rplidar-node-guide/rplidar_node_guide.pdf`.

```bash
docker compose exec -T ros2 bash -lc "source /opt/ros/humble/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install"
# robot: PICO_IP is printed on the Pico's USB serial every 5 s
docker compose exec -T ros2 bash -lc "source ros2_ws/install/setup.bash && ros2 run rplidar_ros rplidar_node --ros-args -p channel_type:=tcp -p tcp_ip:=PICO_IP -p tcp_port:=20108 -p frame_id:=laser -p scan_mode:=Standard"
# bench (lidar on USB, serial_tcp_bridge.ps1 running): use tcp_ip:=192.168.65.254 instead
```

One subfolder per module. Inside the container the path gains the prefix:
`module02/rosa_agent.py` on the host is `/workspace/module02/rosa_agent.py`
in Docker.

Course write-ups, screenshots and submitted PDFs stay in
`dev/Courses/EN.665.715…/Module N/` — this repo holds code and the maps the
code runs on. Edit `maps/factory_floor/factory_floor.dwg` in AutoCAD, then
re-export the DXF (`DXFOUT`) so the server sees the change; do not rerun
`draw_factory_floor.py` on the master — it rebuilds from scratch.

## Everyday commands

Run all of these from this folder.

```bash
docker compose up -d --build     # first time, or after editing the Dockerfile
docker compose up -d             # normal start
docker compose exec ros2 bash    # interactive shell inside the container
docker compose down              # stop and remove the container
docker compose logs ros2         # debug a container that won't start
docker ps                        # expect rosa-ros2, status Up
```

Every non-interactive container command must source ROS 2 first:

```bash
docker compose exec ros2 bash -c "source /opt/ros/humble/setup.bash && ros2 topic list"
docker compose exec ros2 bash -c "source /opt/ros/humble/setup.bash && python3 /workspace/module02/rosa_agent.py"
```

## The two rules that break setups

1. **Ollama runs on the host, not in the container.** From inside Docker it is
   at `http://host.docker.internal:11434` — never `localhost`, which inside a
   container means the container itself. On Windows + WSL 2, `network_mode:
   host` maps to the WSL VM rather than Windows, which is why
   `extra_hosts: ["host.docker.internal:host-gateway"]` is in the compose file.

2. **The model must support tool calling**, or ROSA describes actions instead
   of taking them — the usual cause of "the agent talks but nothing happens."
   `llama3.2` and `mistral` both do.

## Adding dependencies in later modules

Add a new `RUN pip3 install ...` / `apt-get install ...` layer near the marked
comment in the `Dockerfile`, then `docker compose up -d --build`. Keeping new
packages in their own layer avoids re-running the large base installs.
Expected later: Navigation2, Gazebo, micro-ROS, `robot_localization`, BNO055
driver.
