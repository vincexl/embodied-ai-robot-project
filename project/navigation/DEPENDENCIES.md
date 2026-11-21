# Navigation dependencies

Claude-written (2026-11-20). Everything for the default `matcher:=icp` is
already in `rosa-ws-ros2:latest` (numpy 2.2.6, PyYAML, rclpy, robot_localization,
tf2_ros, std_srvs, visualization_msgs, nav_msgs).

Only the AMCL fallback (`matcher:=amcl`, decision D6) needs more:

| apt package | Why |
|---|---|
| `ros-humble-nav2-amcl` | the AMCL node |
| `ros-humble-nav2-lifecycle-manager` | brings map_server and amcl to active |

(`ros-humble-nav2-map-server` is already in the image.)

Test note: the image's `anyio` pytest plugin fails to import with its pytest
6.2.5. Run pytest with `-p no:anyio`.
