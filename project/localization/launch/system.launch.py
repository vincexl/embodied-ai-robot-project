"""Final system localization + navigation, the same in simulation and on the car (RW-3).

Claude-written (2026-11-20).

    ros2 launch /workspace/project/localization/launch/system.launch.py mode:=sim
    ros2 launch /workspace/project/localization/launch/system.launch.py mode:=real
    ... matcher:=amcl          # fallback localizer (D6): nav2_amcl on maps/<plan>/map.pgm
    ... executor:=false        # the agent runs the executor in its own process (navigation.api)
    ... mission:=/workspace/maps/paper_test/mission.json
    ... run_dir:=<run folder>  # localizer writes <run_dir>/estimate/updates.csv (W6 layout)
    ... corrections:=off       # D5: dock match only, then wheel + IMU (map -> odom frozen)
Geometry (lidar, pen tip, footprint) comes from project/sim/robot/cad_offsets.yaml (W2).
In sim mode the S5 hook /localization/inject_false_update is enabled.

Starts
  wheel_odometry     /pico/wheel_ticks -> /wheel/odom          (scripts/odometry_node.py)
  ekf_filter_node    wheels + IMU -> /odometry/filtered, odom -> base_link (config/ekf_odom.yaml)
  drawing_localizer  /scan vs the drawing -> /odometry/global, map -> odom, /localization/health
  job_planner        /job/plan, /job/plan_json, /job/plan_text
  line_executor      /nav/execute_line -> /nav/result (only with executor:=true)
  laser_mount, imu_mount   static TFs from cad_offsets.yaml (real mode only; in sim the
                     robot_state_publisher of project/sim already publishes them)
  [matcher:=amcl]    map_server + amcl + lifecycle manager (needs ros-humble-nav2-amcl,
                     see project/navigation/DEPENDENCIES.md); amcl's TF is off, its pose goes
                     through the same gate in drawing_localizer

What mode changes: use_sim_time (Gazebo clock) and who publishes the sensor mounts. Topic
names, nodes, parameters and the agent's tools are the same.
"""
import json
import math
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))     # project/localization
PROJECT = os.path.dirname(HERE)
sys.path.insert(0, PROJECT)
ODOMETRY_NODE = os.path.join(HERE, "scripts", "odometry_node.py")
EKF_ODOM = os.path.join(HERE, "config", "ekf_odom.yaml")
NODES = os.path.join(PROJECT, "navigation", "nodes")


def _setup(context):
    from navigation.api import active_mission_path   # noqa: E402
    from navigation.robot import load_geometry       # noqa: E402

    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("sim", "real"):
        raise RuntimeError(f"mode must be sim or real, not '{mode}'")
    sim = mode == "sim"
    matcher = LaunchConfiguration("matcher").perform(context)
    mission = LaunchConfiguration("mission").perform(context) or str(active_mission_path())
    run_executor = LaunchConfiguration("executor").perform(context).lower() == "true"
    corrections = LaunchConfiguration("corrections").perform(context).lower()
    if corrections not in ("on", "off"):
        raise RuntimeError(f"corrections must be on or off, not '{corrections}'")
    geo = load_geometry()
    ros_args = ["--ros-args", "-p", f"use_sim_time:={'true' if sim else 'false'}"]
    common = {"use_sim_time": sim}

    actions = [
        ExecuteProcess(cmd=["python3", ODOMETRY_NODE] + ros_args + [
            "-p", f"wheel_diameter:={geo.wheel_diameter}", "-p", f"wheel_separation:={geo.track}",
            "-p", "linear_speed_std:=0.03", "-p", "turn_rate_std:=0.10"], output="screen"),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             parameters=[EKF_ODOM, common], output="screen"),
        ExecuteProcess(cmd=["python3", os.path.join(NODES, "localizer_node.py")] + ros_args + [
            "-p", f"mission:={mission}", "-p", f"matcher:={matcher}",
            "-p", f"laser_x:={geo.laser[0]}", "-p", f"laser_y:={geo.laser[1]}",
            "-p", f"laser_yaw:={geo.laser[2]}",
            "-p", f"run_dir:={LaunchConfiguration('run_dir').perform(context)}",
            "-p", f"allow_injection:={'true' if sim else 'false'}",
            # looser start match on the real car: with 0.5 and 2 deg it refused to start on good
            # scans (2026-11-28: spread 1.51 deg while the car was being set down)
            "-p", f"init_agree_yaw_deg:={0.5 if sim else 1.0}",
            "-p", f"ambiguity_yaw_deg:={2.0 if sim else 5.0}",
            "-p", f"corrections:={'true' if corrections == 'on' else 'false'}"], output="screen"),
        ExecuteProcess(cmd=["python3", os.path.join(NODES, "planner_node.py")] + ros_args + [
            "-p", f"mission:={mission}"], output="screen"),
    ]
    if run_executor:
        actions.append(ExecuteProcess(cmd=["python3", os.path.join(NODES, "executor_node.py")] + ros_args + [
            "-p", f"mission:={mission}"], output="screen"))
    if not sim:
        actions += [
            Node(package="tf2_ros", executable="static_transform_publisher", name="laser_mount",
                 arguments=["--x", str(geo.laser[0]), "--y", str(geo.laser[1]), "--z", "0.094",
                            "--yaw", str(geo.laser[2]), "--frame-id", "base_link", "--child-frame-id", "laser"]),
            Node(package="tf2_ros", executable="static_transform_publisher", name="imu_mount",
                 arguments=["--x", "0", "--y", "0", "--z", "0.04",
                            "--frame-id", "base_link", "--child-frame-id", "imu_link"]),
            Node(package="tf2_ros", executable="static_transform_publisher", name="pen_mount",
                 arguments=["--x", str(geo.pen[0]), "--y", str(geo.pen[1]), "--z", "-0.033",
                            "--frame-id", "base_link", "--child-frame-id", "pen_tip"]),
        ]
    if matcher == "amcl":
        with open(mission) as f:
            dock = json.load(f)["dock"]
        map_yaml = os.path.join(os.path.dirname(mission), "map.yaml")
        actions += [
            Node(package="nav2_map_server", executable="map_server", name="map_server",
                 parameters=[{"yaml_filename": map_yaml, **common}], output="screen"),
            Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen",
                 parameters=[{**common, "tf_broadcast": False, "set_initial_pose": True,
                              "initial_pose": {"x": dock["x"], "y": dock["y"],
                                               "yaw": math.radians(dock["heading_deg"])},
                              "robot_model_type": "nav2_amcl::DifferentialMotionModel",
                              "laser_min_range": 0.12, "max_beams": 180,
                              "update_min_d": 0.02, "update_min_a": 0.05,
                              "base_frame_id": "base_link", "odom_frame_id": "odom",
                              "global_frame_id": "map", "scan_topic": "/scan"}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                 name="lifecycle_manager_localization", output="screen",
                 parameters=[{**common, "autostart": True, "node_names": ["map_server", "amcl"]}]),
        ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim", description="sim | real"),
        DeclareLaunchArgument("matcher", default_value="icp", description="icp | amcl (fallback)"),
        DeclareLaunchArgument("mission", default_value="", description="mission.json (default: active plan)"),
        DeclareLaunchArgument("run_dir", default_value="",
                              description="run folder: the localizer writes estimate/updates.csv there"),
        DeclareLaunchArgument("corrections", default_value="on",
                              description="on | off (D5: off = dock match, then wheel + IMU only)"),
        DeclareLaunchArgument("executor", default_value="false",
                              description="true: start the executor node (the agent normally runs it in-process)"),
        OpaqueFunction(function=_setup),
    ])
