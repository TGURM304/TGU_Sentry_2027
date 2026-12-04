"""Start MCU telemetry and Foxglove Bridge with the vehicle configuration."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('sentry_bringup')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=os.path.join(bringup_dir, 'config', 'host_comm.yaml'),
        ),
        Node(
            package='host_comm',
            executable='host_comm_node',
            name='host_comm',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
        ),
    ])
