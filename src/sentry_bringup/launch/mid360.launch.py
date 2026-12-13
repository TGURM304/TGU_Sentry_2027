"""独立启动 MID-360 数据采集与可视化"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('sentry_bringup')) / 'config' / 'lio.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('foxglove', default_value='true'),
        Node(
            package='mid360_driver', executable='mid360_driver_node',
            parameters=[str(config)], output='screen',
            on_exit=Shutdown(reason='MID-360 驱动已退出'),
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge',
            condition=IfCondition(LaunchConfiguration('foxglove')), output='screen',
        ),
    ])
