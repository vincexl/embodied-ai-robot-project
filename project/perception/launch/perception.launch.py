"""Perception and safety nodes (W4): object detector, line check, and in real
mode the downward camera reader.

Claude-written (2026-11-20).

    ros2 launch /workspace/project/perception/launch/perception.launch.py \
        mission_path:=/workspace/maps/paper_test mode:=real camera_url:=http://CAMERA_IP/capture
    ros2 launch ... mode:=sim     # Gazebo publishes /camera/down/image itself

Arguments: mode (sim|real), mission_path (job folder or mission.json),
camera_url (real mode; use .../capture: single photos, camera_hz a second, default 5. The
:81/stream address sends about 20 pictures a second on the car's own Wi-Fi channel and made
the car's data stall for up to 2.4 s at a time, 13 times in 90 s against once with photos,
2026-11-30), camera_led (LED brightness 0..255 the camera node sets,
default 40; the blank-paper reference was taken at that level), camera_view (true: also
start camera_view_node.py, which writes the camera's live picture to
<repo>/log/camera_view/ for a browser window on the recorded screen), calibration_path
(default config/camera_down.yaml; in sim use the file written by
calibrate_camera.py --default with the sim camera's size and field of view),
summary_log (VS-5 JSONL, optional).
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
        # Quote strings as YAML so an empty value ('') still parses; bools and numbers stay
        # bare, or the node would get a string where it declared a number.
        bare = name in ("use_sim_time", "led_duty", "missing_limit_m", "capture_hz")
        cmd += ["-p", [name, ":=", value] if bare else [name, ":='", value, "'"]]
    return ExecuteProcess(cmd=cmd, output="screen", condition=condition)


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim"),
        DeclareLaunchArgument("mission_path", default_value=""),
        DeclareLaunchArgument("camera_url", default_value=""),
        DeclareLaunchArgument("camera_led", default_value="40"),
        DeclareLaunchArgument("camera_hz", default_value="5.0"),     # photos a second (.../capture)
        DeclareLaunchArgument("camera_view", default_value="false"),  # live picture for the screen
        # 0.05 = stop a line whose ink is missing for 5 cm (VS-4). 0 = no live alarm: the
        # camera only scores each line after it is drawn (the default since 2026-11-30).
        DeclareLaunchArgument("missing_limit_m", default_value="0.0"),
        DeclareLaunchArgument("calibration_path", default_value=""),
        DeclareLaunchArgument("summary_log", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value=PythonExpression(
            ["'true' if '", arg("mode"), "' == 'sim' else 'false'"])),
        node("object_detector_node.py", ("mission_path", arg("mission_path")),
             ("use_sim_time", arg("use_sim_time"))),
        node("line_check_node.py", ("mission_path", arg("mission_path")),
             ("calibration_path", arg("calibration_path")),
             ("missing_limit_m", arg("missing_limit_m")),
             ("summary_log", arg("summary_log")), ("use_sim_time", arg("use_sim_time")),
             # Real car without a camera address: no line check. With no pictures it never sees
             # ink and raises "line missing" 18 cm into every pen-down line (take ink3, 2026-11-29).
             condition=IfCondition(PythonExpression(
                 ["'", arg("mode"), "' == 'sim' or '", arg("camera_url"), "' != ''"]))),
        node("camera_down_node.py", ("url", arg("camera_url")), ("led_duty", arg("camera_led")),
             ("capture_hz", arg("camera_hz")),
             condition=IfCondition(PythonExpression(["'", arg("mode"), "' == 'real' and '", arg("camera_url"), "' != ''"]))),
        node("camera_view_node.py",
             condition=IfCondition(PythonExpression(["'", arg("camera_view"), "' == 'true'"]))),
    ])
