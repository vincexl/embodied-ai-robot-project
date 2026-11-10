"""Final project localization: wheels + IMU, with and without the lidar.

Starts, on the real robot:
  wheel_odometry    /pico/wheel_ticks -> /wheel/odom          (scripts/odometry_node.py)
  ekf_filter_node   wheels + IMU      -> /odometry/filtered   (config/ekf_odom.yaml)
  slam_toolbox      /scan             -> /pose                (config/slam_toolbox.yaml)
  ekf_lidar_node    wheels + IMU + /pose -> /odometry/global  (config/ekf_lidar.yaml)
  imu_mount, laser_mount: where the IMU and the lidar sit on the robot

Needs the Pico's /pico/wheel_ticks and /pico/imu/data (micro-ROS agent) and /scan
(my_rplidar) to be running. Start it with the robot on its start mark: the map is
built fresh each time, starting there.

    ros2 launch /workspace/project/localization/launch/localization.launch.py
    ros2 launch /workspace/project/localization/launch/localization.launch.py \
        laser_x:=0.065 laser_y:=0.002      # only if a tape disagrees with the CAD
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ODOMETRY_NODE = os.path.join(HERE, "scripts", "odometry_node.py")
EKF_ODOM = os.path.join(HERE, "config", "ekf_odom.yaml")
EKF_LIDAR = os.path.join(HERE, "config", "ekf_lidar.yaml")
SLAM = os.path.join(HERE, "config", "slam_toolbox.yaml")


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        # Calibrated wheels (module-7-kinematics-control/CALIBRATION.md, Oct 27).
        # The odometry node's own defaults are the uncalibrated 0.0635 / 0.127.
        DeclareLaunchArgument("wheel_diameter", default_value="0.0659"),
        DeclareLaunchArgument("wheel_separation", default_value="0.1338"),
        # How much the EKFs trust the wheels (1 standard deviation)
        DeclareLaunchArgument("wheel_speed_std", default_value="0.03"),
        DeclareLaunchArgument("wheel_turn_rate_std", default_value="0.10"),
        # Where the BNO055 sits, measured from base_link (the midpoint between the
        # wheels): metres and radians. Same defaults as Module 8.
        DeclareLaunchArgument("imu_x", default_value="0.0"),
        DeclareLaunchArgument("imu_y", default_value="0.0"),
        DeclareLaunchArgument("imu_z", default_value="0.04"),
        DeclareLaunchArgument("imu_roll", default_value="0.0"),
        DeclareLaunchArgument("imu_yaw", default_value="0.0"),
        # Where the lidar's centre sits, measured from base_link; yaw 0 = arrow forward.
        # From the Onshape "ROBOT CAR" export (Oct 13), the same CAD as the module 6 URDF:
        # the C1's round cap is centred 60.9 mm ahead of the axle midpoint, on the centre
        # line; its scan window is 90-98 mm above the axles. Check x with a tape if the
        # lidar was remounted since.
        DeclareLaunchArgument("laser_x", default_value="0.061"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.094"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0"),

        # Wheel encoders -> /wheel/odom (no TF: the EKF owns odom -> base_link)
        ExecuteProcess(cmd=[
            "python3", ODOMETRY_NODE, "--ros-args",
            "-p", ["wheel_diameter:=", arg("wheel_diameter")],
            "-p", ["wheel_separation:=", arg("wheel_separation")],
            "-p", ["linear_speed_std:=", arg("wheel_speed_std")],
            "-p", ["turn_rate_std:=", arg("wheel_turn_rate_std")],
        ], output="screen"),

        # Where the sensors sit on the robot
        Node(package="tf2_ros", executable="static_transform_publisher", name="imu_mount",
             arguments=["--x", arg("imu_x"), "--y", arg("imu_y"), "--z", arg("imu_z"),
                        "--roll", arg("imu_roll"), "--pitch", "0", "--yaw", arg("imu_yaw"),
                        "--frame-id", "base_link", "--child-frame-id", "imu_link"],
             output="screen"),
        Node(package="tf2_ros", executable="static_transform_publisher", name="laser_mount",
             arguments=["--x", arg("laser_x"), "--y", arg("laser_y"), "--z", arg("laser_z"),
                        "--yaw", arg("laser_yaw"),
                        "--frame-id", "base_link", "--child-frame-id", "laser"],
             output="screen"),

        # EKF without lidar: wheels + IMU -> /odometry/filtered, odom -> base_link
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             parameters=[EKF_ODOM], output="screen"),

        # The lidar's position: each scan matched against a map built during the run
        Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
             parameters=[SLAM], output="screen"),

        # EKF with lidar: the same EKF + slam_toolbox's position -> /odometry/global, map -> odom
        Node(package="robot_localization", executable="ekf_node", name="ekf_lidar_node",
             parameters=[EKF_LIDAR],
             remappings=[("odometry/filtered", "/odometry/global")], output="screen"),
    ])
