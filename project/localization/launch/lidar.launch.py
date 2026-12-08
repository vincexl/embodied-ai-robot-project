"""The car's lidar over the Pico's TCP bridge, with the watchdog that restarts the driver when
/scan goes silent (project/experiments/real_world/lidar_watchdog.py). Real car only.

Claude-written, 2026-11-28. In the ros2 container:
    ros2 launch /workspace/project/localization/launch/lidar.launch.py
    ... ip:=10.0.0.181        the Pico's address
It loads the rplidar_ros workspace itself, so a plain shell is enough.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

WS = "/workspace/ros2_ws/install/setup.bash"
WATCHDOG = "/workspace/project/experiments/real_world/lidar_watchdog.py"


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ip", default_value="10.0.0.181", description="the Pico's IP address"),
        # $0 is the address: passed as an argument, so it is never parsed as shell code
        ExecuteProcess(cmd=["bash", "-c", f'source {WS} && exec python3 -u {WATCHDOG} --ip "$0"',
                            LaunchConfiguration("ip")], output="screen"),
    ])
