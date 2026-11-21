"""Perception and safety nodes (W4): object detector, line check, and in real
mode the downward camera reader.

Claude-written (2026-11-20).

    ros2 launch /workspace/project/perception/launch/perception.launch.py \
        mission_path:=/workspace/maps/paper_test mode:=real camera_url:=http://CAMERA_IP:81/stream
    ros2 launch ... mode:=sim     # Gazebo publishes /camera/down/image itself

Arguments: mode (sim|real), mission_path (job folder or mission.json),
camera_url (real mode), calibration_path (default config/camera_down.yaml;
in sim use the file written by calibrate_camera.py --default with the sim
camera's size and field of view), summary_log (VS-5 JSONL, optional).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(HERE, "scripts")


def node(script, *params, condition=None):
    cmd = ["python3", os.path.join(SCRIPTS, script), "--ros-args"]
    for name, value in params:
        # Quote strings as YAML so an empty value ('') still parses; bools stay bare.
        cmd += ["-p", [name, ":=", value] if name == "use_sim_time" else [name, ":='", value, "'"]]
    return ExecuteProcess(cmd=cmd, output="screen", condition=condition)


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim"),
        DeclareLaunchArgument("mission_path", default_value=""),
        DeclareLaunchArgument("camera_url", default_value=""),
        DeclareLaunchArgument("calibration_path", default_value=""),
        DeclareLaunchArgument("summary_log", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value=PythonExpression(
            ["'true' if '", arg("mode"), "' == 'sim' else 'false'"])),
        node("object_detector_node.py", ("mission_path", arg("mission_path")),
             ("use_sim_time", arg("use_sim_time"))),
        node("line_check_node.py", ("mission_path", arg("mission_path")),
             ("calibration_path", arg("calibration_path")),
             ("summary_log", arg("summary_log")), ("use_sim_time", arg("use_sim_time"))),
        node("camera_down_node.py", ("url", arg("camera_url")),
             condition=IfCondition(PythonExpression(["'", arg("mode"), "' == 'real'"]))),
    ])
