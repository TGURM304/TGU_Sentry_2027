"""三维回环建图及二维场地地图采集"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_bringup'))
    params = yaml.safe_load((share / 'config' / 'lio.yaml').read_text(encoding='utf-8'))
    return LaunchDescription([
        # 仅采集二维地图时可用 loop_enabled:=false 避免回环修正重置实时栅格
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'lio.launch.py')),
            launch_arguments={
                'navigation': 'false', 'full_mapping': 'true', 'static_map': 'false',
            }.items(),
        ),
        Node(
            package='world_model', executable='map_saver', output='screen',
            parameters=[{
                'timeout_s': params['lio']['ros__parameters']['timeout_s'],
                'map_period_s': params['world_model']['ros__parameters']['global']['publish_period_s'],
                'occupied_threshold': params['navigation']['ros__parameters']['occupied_threshold'],
            }],
        ),
    ])
