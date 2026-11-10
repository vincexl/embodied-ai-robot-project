"""Start my_rplidar's lidar_node with every parameter it declares.

    ros2 launch my_rplidar lidar.launch.py                         # robot: lidar on the Pico
    ros2 launch my_rplidar lidar.launch.py tcp_ip:=192.168.65.254  # bench bridge on the PC
    ros2 launch my_rplidar lidar.launch.py respawn:=true           # restart after a lost link
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# One table: every entry becomes a launch argument AND a node parameter, so a
# parameter cannot be declared and then forgotten (Slamtec's C1 launch file
# forgets tcp_ip). Defaults match the declare_parameter defaults in lidar_node.cpp.
NODE_PARAMS = {
    'channel_type': 'tcp',
    'serial_port': '/dev/ttyUSB0',
    'serial_baudrate': '460800',
    'tcp_ip': '10.0.0.181',
    'tcp_port': '20108',
    'frame_id': 'laser',
    'scan_mode': 'Standard',
    'num_bins': '720',
    'link_delay_ms': '0.0',      # one-way Wi-Fi delay to subtract from the scan stamp
    'range_min': '0.12',         # drop returns closer than this: the car's own parts (5-7 cm)
}


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=value)
            for name, value in NODE_PARAMS.items()]
    # Not a node parameter: tells launch whether to restart the node when it exits.
    # lidar_node shuts itself down after 5 failed grabs in a row (about 10 s).
    args.append(DeclareLaunchArgument(
        'respawn', default_value='false',
        description='Restart lidar_node 3 s after it exits (use on the robot)'))

    node = Node(
        package='my_rplidar',
        executable='lidar_node',
        name='lidar_node',
        parameters=[{name: LaunchConfiguration(name) for name in NODE_PARAMS}],
        respawn=LaunchConfiguration('respawn'),
        respawn_delay=3.0,
        output='screen',
    )
    return LaunchDescription(args + [node])
