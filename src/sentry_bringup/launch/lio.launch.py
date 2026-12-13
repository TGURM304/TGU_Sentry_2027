"""启动 MID-360 激光惯性里程计"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_bringup'))
    config = share / 'config' / 'lio.yaml'
    driver = yaml.safe_load(config.read_text(encoding='utf-8'))['mid360_driver_node']['ros__parameters']
    if driver['is_topic_name_with_lidar_ip']:
        raise ValueError('基础 LIO 仅支持单雷达固定话题')
    inputs = {key: driver[key] for key in ('lidar_topic', 'imu_topic', 'lidar_frame', 'imu_frame')}
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'mid360.launch.py')),
            launch_arguments={'foxglove': LaunchConfiguration('foxglove')}.items(),
            condition=IfCondition(LaunchConfiguration('driver')),
        ),
        Node(
            package='lio', executable='lio_node', output='screen',
            parameters=[str(config), inputs, {'config_file': str(config)}],
            on_exit=Shutdown(reason='激光惯性里程计已退出'),
        ),
    ])
