# rosa-ws: class project code

Class project for **EN.665.715 Embodied Agentic AI for Robotic Control**
(Fall 2026), by Xiaolei (Vincent) Hu.

The project is a ROSA agent, running on a local Ollama model, that drives a
Pico 2 W robot car. The agent doesn't set motor power. It sends speed
commands, a PID loop on each wheel follows them, and an EKF tracks the car's
position from calibrated wheel odometry and the BNO055 IMU. An RPLIDAR C1 on
the car checks where it actually went.

## Hardware

| Part | Role | Connection |
|---|---|---|
| Raspberry Pi Pico 2 W (RP2350) | runs the car firmware; Wi-Fi link to the host | |
| 2 DC gear motors with Hall encoders | drive wheels; 12 pulses per motor turn x 1:90 gearbox x 4 edges = 4320 counts per wheel turn | encoders: left GP10/GP11, right GP8/GP9 |
| TB6612FNG dual motor driver | powers the motors from the battery | PWMA GP18, AIN1/AIN2 GP14/GP15, PWMB GP16, BIN1/BIN2 GP13/GP12, STBY GP17 |
| BNO055 IMU (I2C address 0x28) | heading, gyro and acceleration | I2C0, SDA GP20, SCL GP21 |
| Slamtec RPLIDAR C1 (C1M1-R2) | 360 degree scans; checks where the car really went | UART0, GP0 to lidar RX, GP1 from lidar TX, 460800 baud; 5 V supply |
| 0-25 V voltage sensor (30 k / 7.5 k divider) | battery voltage, divided by 5 | S to GP26 (ADC0) |
| 3-cell battery pack (about 12 V) | main power; motor supply on TB6612FNG VM | |
| AMS1117 3.3 V regulator | battery to Pico VSYS | |
| DROK 5 V buck regulator | 5 V rail (ESP32-CAM) | |
| ESP32-CAM | camera, used in the Module 8 vision lab | own 5 V supply |
| Two half breadboards and chassis | | |
| Host computer | Docker (ROS 2, micro-ROS agent, lidar node, EKF) and Ollama | Wi-Fi |

Wheel diameter 0.0659 m and track width 0.1338 m come from the calibration in
`project/docs/CALIBRATION.md`. The lidar sits 6.1 cm ahead of the axle center
and 9.4 cm above it, on the centerline, facing forward (offsets from the CAD
model). The experiments ran on a laptop with an Intel Core Ultra 9 275HX,
32 GB of memory and an RTX 5070 Ti laptop GPU, on Windows 11.

## ROSA agent and tools

`project/agent/agent.py` is a line-marking agent for the car. It reads the
planned lines from the floor plan, keeps a job log of which lines are done, and
drives the car to and along a line when the operator confirms. The car has no
pen yet, so "painting" a line means driving along it. The agent runs on Ollama
`qwen3:8b` (temperature 0, 16384-token context).

Positions are in the drawing frame of `maps/factory_floor/factory_floor.dxf`, in
meters. The EKF starts at (0, 0) where the car stood when localization was
launched, and `CAR_DOCK` (default `3.0,6.75,0`, as x, y, heading in degrees) says
where that spot is on the drawing.

| Tool | Source | What it does | Inputs | Outputs | Safety checks |
|---|---|---|---|---|---|
| `get_robot_pose` | `car_tools.py` | car position and heading from the localization estimate | none | `x`, `y` (m), `heading_deg`, `frame`, `estimate` (topic) | error if no estimate arrives within 10 s; with `/odometry/global`, error if the lidar sends no scans |
| `get_car_status` | `car_tools.py` | drive state and battery voltage reported by the Pico | none | `drive` (stopped / driving / timeout), `battery_v`, `age_s`, `ready`, `reason` | `ready` is false if the status is older than 3 s or the battery is low |
| `drive_straight` | `car_tools.py` | drives forward or backward, holding the heading | `meters` (negative = backward) | measured `moved_forward_m`, `moved_left_m`, `turned_deg`, end `pose` | at most 3 m per call; refuses with no recent status or a battery under 11.0 V; one move at a time; stops the car if the move fails |
| `turn_in_place` | `car_tools.py` | turns on the spot | `degrees` (positive = left) | measured motion and end `pose` | -180 to 180 degrees; same checks as `drive_straight` |
| `go_to_point` | `car_tools.py` | turns toward a point and drives to it, re-aiming up to 3 times until within 5 cm | `x`, `y` (drawing frame, m) | measured motion, end `pose`, `miss_m` | refuses points over 3 m away (the operator leads the car closer); same checks as `drive_straight` |
| `stop_robot` | `car_tools.py` | stops the car | none | `stopped`, `pose` | also runs when the agent exits and on `/abort` |
| `get_planned_lines` | `floorplan_server.py` (MCP) | lists the planned lines on the DXF `PLANNED_MARKING` layer | none | per line: `id`, type, `start`, `end`, `length_m`, `points`; `warnings` | returns an error instead of crashing if the DXF can't be read; warns on duplicate ids, unknown units and a DXF older than the DWG |
| `check_work_zone` | `floorplan_server.py` (MCP) | distance from the car to a line's start, and whether it has arrived | `x`, `y`; optional `line_id`, `exclude_ids`, `zone_radius_m` (10), `arrive_radius_m` (0.5) | `line_id`, `mode`, `start`, `distance_m`, `state` (outside / in_zone / arrived), `also_in_zone`, `warnings` | rejects radii unless 0 < arrive < zone; error with the known ids for an unknown line; `exclude_ids` keeps finished lines out |
| `record_marking` | `job_memory_server.py` (MCP) | appends one episode to `maps/factory_floor/asbuilt/job_log.jsonl` | `line_id`, `outcome` (Running / Aborted / Done), `progress_m`, `sensor_reading`, `note` | the stored record | rejects any other outcome and a negative `progress_m` |
| `get_line_status` | `job_memory_server.py` (MCP) | latest episode per line, and the lines already done | optional `line_id` | per-line status, `completed_ids` | a line never recorded is `unknown` and the agent must ask the operator; a line still `Running` at start-up was cut off and also needs the operator |

The agent only moves the car when the operator asks, checks `get_car_status`
first, never picks a line that is done, and prefers to resume an aborted line.
Painting only happens through the operator's commands, which run in code
without the LLM:

| Command | What it does |
|---|---|
| `/goto <line>` | drives to the line's start and reports whether the car has arrived |
| `/confirm <line>` | refuses unless `check_work_zone` says `arrived`; then records Running, drives along every point of the line, and records Done with the distance driven (or Aborted with the distance so far if a move fails) |
| `/abort <line> <meters> [note]` | stops the car and records the line as Aborted |
| `/status`, `/nearby` | job log, and unfinished lines near the car |
| `/stop`, `/quit` | stop the car; quit (also stops the car) |

Run it in the `rosa-ros2` container, with the car connected:

```bash
ros2 launch /workspace/project/localization/launch/localization.launch.py
ros2 launch my_rplidar lidar.launch.py        # needed for the default /odometry/global
python3 /workspace/project/agent/agent.py
```

Settings are environment variables: `CAR_FEEDBACK` (`/odometry/global` by
default; `/odometry/filtered` steers on wheels and IMU only), `CAR_DOCK`,
`CAR_MAX_MOVE_M` (3.0) and `CAR_LOW_BATTERY_MV` (11000).

The tools and job commands were tested in Docker against a simulated car that
turns `/pico/cmd_vel` into odometry: all checks passed, `go_to_point` ended
within 1 cm of its goal, and `/confirm` drove a 23.2 m line as 23.22 m. They
have not been run on the real car yet.

## Before you build

Each firmware folder has a `wifi_config.example.h`. Copy it to `wifi_config.h`
and fill in your 2.4 GHz network name and password, plus the IP address of the
computer running the micro-ROS agent. Git ignores `wifi_config.h`, so your
password stays out of the repository.

Generated folders are not in the repository either: `build/`, `install/`,
`log/`, `.pio/`, the micro-ROS builder's work tree and `libmicroros/`. Rebuild
`libmicroros/` with `project/micro-ros-builder/build-library.sh`.

If your network or antivirus intercepts HTTPS (pip fails inside Docker with
`CERTIFICATE_VERIFY_FAILED`), put its root certificate (`.crt`) in a `certs/`
folder here. The Dockerfile trusts any certificate it finds there and skips the
step when the folder is missing. Git ignores `certs/`.

## Layout

```
rosa-ws/
  Dockerfile           ROS 2 Humble + rclpy + ROSA + LangChain, robot_localization, slam_toolbox
  docker-compose.yml   ros2 service (container rosa-ros2, mounts . -> /workspace)
                       and micro-ros-agent (UDP port 8888, for the Pico)
  .dockerignore
  maps/                robot maps; factory_floor/ = DWG master + DXF export read
                       by the floorplan MCP server, asbuilt/ = robot-written output
  project/             course-project code
    agent/             ROSA line-marking agent: car_tools.py + floorplan and job-memory MCP servers
    firmware/pico_fusion_lidar/  car firmware: wheels, PID, BNO055, battery, lidar bridge
    localization/      EKF with and without lidar, slam_toolbox, move_test.py
    micro-ros-builder/ builds libmicroros/ into firmware/pico_fusion_lidar/
    docs/CALIBRATION.md   wheel calibration (copied from the Module 7 lab)
    pico2w_lidar_bridge/  lidar-only firmware: Pico UART0 (GP0/GP1) <-> Wi-Fi TCP port 20108;
                       logs and the Pico's IP address on USB serial. Tested with the
                       C1 on Nov 3, 2026. wifi_config.h holds the SSID/password.
  ros2_ws/             colcon workspace for ROS 2 packages (build/install/log are generated)
    src/my_rplidar/    my own ROS 2 lidar node on the Slamtec SDK (in progress)
    src/rplidar_ros/   Slamtec RPLIDAR node, ros2 branch (git submodule;
                       C1: 460800 baud, Standard mode)
    tools/scan_probe.py   logs scans for the lidar experiments
    tools/compare_scans.py   compares one scan from rplidar_node with one from my_rplidar
    tools/serial_tcp_bridge.ps1   bench only: USB lidar on COMx -> 127.0.0.1:20108
                       (tcp_ip:=192.168.65.254 from the container)
```

## Car firmware

`project/firmware/pico_fusion_lidar/` is the firmware the car runs. It targets
the Pico 2 W (`PICO_BOARD pico2_w`, Pico SDK 2.3.1) and builds to
`pico_fusion.uf2`. Over Wi-Fi it talks to the micro-ROS agent on UDP port 8888:

| Direction | Topic | Type | Contents |
|---|---|---|---|
| publishes | `/pico/wheel_ticks` | `std_msgs/Int32MultiArray` | left and right encoder counts, 50 Hz |
| publishes | `/pico/imu/data` | `sensor_msgs/Imu` | BNO055 orientation, gyro and acceleration, 50 Hz |
| publishes | `/pico/drive/status` | `std_msgs/Int32MultiArray` | drive status (0 stopped, 1 driving, 2 timeout) and battery mV |
| subscribes | `/pico/cmd_vel` | `geometry_msgs/Twist` | drive command, followed by a PID loop on each wheel |
| subscribes | `/pico/imu/std` | `std_msgs/Float32MultiArray` | uncertainties that set the covariances in `/pico/imu/data` |

The same firmware forwards the lidar. The C1 connects to UART0 (GP0/GP1,
460800 baud), and the Pico passes its raw bytes to TCP port 20108.

## Lidar

On the robot, the lidar data takes this path:
**RPLIDAR C1 -> Pico 2 W (UART0) -> Wi-Fi -> host**. The Pico only forwards
bytes. The host runs the Slamtec SDK and the ROS 2 node with
`channel_type:=tcp`.

```bash
docker compose exec -T ros2 bash -lc "source /opt/ros/humble/setup.bash && cd /workspace/ros2_ws && colcon build --symlink-install"
# robot: PICO_IP is printed on the Pico's USB serial every 5 s
docker compose exec -T ros2 bash -lc "source ros2_ws/install/setup.bash && ros2 run rplidar_ros rplidar_node --ros-args -p channel_type:=tcp -p tcp_ip:=PICO_IP -p tcp_port:=20108 -p frame_id:=laser -p scan_mode:=Standard"
# bench (lidar on USB, serial_tcp_bridge.ps1 running): use tcp_ip:=192.168.65.254 instead
```

## Localization

`project/localization/` runs two position estimates side by side: an EKF on
wheels and IMU only, and the same EKF with `slam_toolbox`'s lidar position
added. Its own README lists the files and the run commands.

## Maps

`maps/factory_floor/factory_floor.dwg` is the master. Edit it in AutoCAD, then
re-export the DXF (`DXFOUT`) so the floorplan MCP server sees the change. Don't
rerun `draw_factory_floor.py` on the master, because it rebuilds the drawing
from scratch.

## Everyday commands

Run these from this folder. The folder is mounted into the container at
`/workspace`, so edits on the host show up in Docker right away, and `.py`
changes need no rebuild. Rebuild only after changing the `Dockerfile`.
Inside the container, `project/localization` on the host is
`/workspace/project/localization`.

```bash
docker compose up -d --build     # first time, or after editing the Dockerfile
docker compose up -d             # normal start
docker compose exec ros2 bash    # interactive shell inside the container
docker compose down              # stop and remove the containers
docker compose logs ros2         # debug a container that won't start
docker ps                        # expect rosa-ros2 and rosa-micro-ros-agent, status Up
```

A non-interactive command has to source ROS 2 first:

```bash
docker compose exec ros2 bash -c "source /opt/ros/humble/setup.bash && ros2 topic list"
```

Only one micro-ROS agent can hold UDP port 8888. If the Module 8 agent is
still running, stop it (`docker compose down` in `module-8-sensor-fusion`)
before starting this one.

## Two mistakes that break the setup

1. **Pointing the agent at `localhost` for Ollama.** Ollama runs on the host,
   not in the container. From inside Docker it is at
   `http://host.docker.internal:11434`. Inside a container, `localhost` means
   the container itself. On Windows with WSL 2, `network_mode: host` maps to
   the WSL VM instead of Windows, which is why the compose file has
   `extra_hosts: ["host.docker.internal:host-gateway"]`.

2. **Using a model without tool calling.** ROSA then describes actions instead
   of taking them. If the agent talks but nothing happens, check this first.
   The agent uses `qwen3:8b`; in the Module 2 lab, `llama3.2` and `mistral`
   didn't call tools reliably.

## Adding dependencies

Add a new `RUN pip3 install ...` or `apt-get install ...` layer near the end
of the `Dockerfile`, before the line that sources ROS 2, then run
`docker compose up -d --build`. A separate layer keeps Docker from re-running
the large base installs.
Navigation2 and Gazebo are not installed yet.
