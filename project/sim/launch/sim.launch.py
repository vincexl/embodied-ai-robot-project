"""Simulated line-marking robot: Gazebo world from a job folder + the robot + the sim nodes.

Claude-written, 2026-11-20 (SM-1, SM-9), from module-6-gazebo-sim/launch/sim.launch.py.

After this launch the ROS graph looks like the real car's (section 6.1): /pico/cmd_vel,
/pico/wheel_ticks, /pico/imu/data, /pico/drive/status, /pico/pen/cmd, /scan,
/camera/down/image, plus the robot's static frames on /tf_static. Start the real
localization (project/localization/launch/localization.launch.py) on top, unchanged.
Sim-only extras: /sim/insert_object, /sim/remove_object, /sim/objects, /sim/pen_trace,
/sim/ground_truth, and the run folder files.

Run inside the sim container (the desktop must be running for the sensors to render):
    ros2 launch /workspace/project/sim/launch/sim.launch.py \
        world:=/workspace/maps/<plan>/world.sdf            # mission.json next to it
    ros2 launch /workspace/project/sim/launch/sim.launch.py gui:=false run_dir:=/workspace/runs/x

Arguments: world, mission (default: mission.json beside world), gui, rviz, run_dir
(default <repo>/runs/sim_<date>_<time>), offsets, slip_std, seed.
"""

import os
import subprocess
import time

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(os.path.dirname(SIM_DIR))
SCRIPTS = os.path.join(SIM_DIR, "scripts")
ROBOT = os.path.join(SIM_DIR, "robot", "linemarker.urdf.xacro")
OFFSETS = os.path.join(SIM_DIR, "robot", "cad_offsets.yaml")
MESHES = os.path.join(SIM_DIR, "robot", "meshes")   # CAD visual meshes (robot/tools/build_cad_meshes.py)
BRIDGE = os.path.join(SIM_DIR, "config", "bridge.yaml")
RVIZ = os.path.join(SIM_DIR, "config", "sim.rviz")
PAPER_WORLD = os.path.join(REPO, "maps", "paper_test", "world.sdf")   # the real-world test plan (W1)

import sys  # noqa: E402
sys.path.insert(0, SCRIPTS)
from gz_util import load_dock, load_offsets, prepare_world  # noqa: E402


def script(name, use_sim_time, *params):
    """Run one of the sim scripts as a ROS node (they are plain files, not a package)."""
    cmd = ["python3", os.path.join(SCRIPTS, name), "--ros-args", "-p", f"use_sim_time:={use_sim_time}"]
    for key, value in params:
        cmd += ["-p", f"{key}:={value}"]
    return ExecuteProcess(cmd=cmd, output="screen")


def setup(context):
    arg = lambda n: context.launch_configurations[n]  # noqa: E731
    world_src = os.path.abspath(arg("world"))
    mission = arg("mission") or os.path.join(os.path.dirname(world_src), "mission.json")
    run_dir = arg("run_dir") or os.path.join(REPO, "runs", time.strftime("sim_%Y%m%d_%H%M%S"))
    offsets_file = arg("offsets")
    gui = arg("gui").lower() == "true"
    sim_time = arg("use_sim_time").lower()
    rviz = (arg("rviz") or arg("gui")).lower() == "true"
    os.makedirs(run_dir, exist_ok=True)

    world_file = os.path.join(run_dir, "world.sdf")
    world = prepare_world(world_src, world_file)
    dock_x, dock_y, dock_yaw = load_dock(mission)
    offsets = load_offsets(offsets_file)
    with open(os.path.join(run_dir, "sim_config.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump({"world_source": world_src, "world_name": world, "mission": mission,
                        "dock": {"x": dock_x, "y": dock_y, "yaw": dock_yaw},
                        "offsets_file": offsets_file, "offsets": offsets,
                        "slip_std": float(arg("slip_std")), "seed": int(arg("seed")), "use_sim_time": sim_time,
                        "gui": gui, "started": time.strftime("%Y-%m-%d %H:%M:%S")}, f, sort_keys=False)

    robot_description = ParameterValue(
        subprocess.check_output(["xacro", ROBOT, f"offsets:={offsets_file}", f"visual:={arg('visual')}",
                                 f"mesh_dir:=file://{MESHES}"], text=True),
        value_type=str)

    actions = [
        # Gazebo server; -r starts the clock at once
        ExecuteProcess(cmd=["ign", "gazebo", "-s", "-r", "-v", "2", world_file], output="screen"),
        # Fixed frames of the robot on /tf_static
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": sim_time == "true"}],
             output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge",
             parameters=[{"config_file": BRIDGE}], output="screen"),
        script("sim_pico_node.py", sim_time, ("track", offsets["wheels"]["track"]),
               ("slip_std", arg("slip_std")), ("seed", arg("seed"))),
        script("sim_sensor_relay.py", sim_time, ("hfov", offsets["camera_down"]["horizontal_fov"])),
        script("sim_truth_node.py", sim_time, ("run_dir", run_dir), ("world", world), ("offsets", offsets_file)),
        script("sim_objects_node.py", sim_time, ("run_dir", run_dir), ("world", world),
               ("person_speed_mps", arg("person_speed_mps"))),
        # Put the robot on its dock once the world is loaded
        TimerAction(period=4.0, actions=[Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-world", world, "-topic", "robot_description", "-name", "linemarker",
                       "-x", str(dock_x), "-y", str(dock_y),
                       "-z", str(offsets["wheels"]["radius"] + 0.003), "-Y", str(dock_yaw)])]),
    ]
    if gui:
        actions.append(ExecuteProcess(cmd=["nice", "-n", "10", "ign", "gazebo", "-g", "-v", "1"],
                                      output="screen"))
    if rviz:
        actions.append(Node(package="rviz2", executable="rviz2", arguments=["-d", RVIZ],
                            parameters=[{"use_sim_time": sim_time == "true"}], output="screen"))
    print(f"[sim.launch] world '{world}' from {world_src}; dock ({dock_x}, {dock_y}, "
          f"{dock_yaw:.3f} rad); run folder {run_dir}")
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=PAPER_WORLD,
                              description="world.sdf of the job folder (W1's generator)"),
        DeclareLaunchArgument("mission", default_value="",
                              description="mission.json; default: next to world.sdf"),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Show Gazebo in the browser desktop (false = headless)"),
        DeclareLaunchArgument("rviz", default_value="",
                              description="Show RViz; default: same as gui"),
        DeclareLaunchArgument("run_dir", default_value="",
                              description="Run folder; default <repo>/runs/sim_<date>_<time>"),
        DeclareLaunchArgument("offsets", default_value=OFFSETS),
        DeclareLaunchArgument("visual", default_value="cad",
                              description="cad = Onshape meshes, simple = boxes and cylinders (visual only)"),
        DeclareLaunchArgument("slip_std", default_value="0.005",
                              description="Wheel slip noise per 20 ms update (odometry noise)"),
        DeclareLaunchArgument("seed", default_value="0"),
        DeclareLaunchArgument("person_speed_mps", default_value="0.15",
                              description="Walking speed of inserted persons (S4: 0.15 m/s)"),
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="Sim nodes on Gazebo's /clock, like system.launch.py mode:=sim"),
        OpaqueFunction(function=setup),
    ])
