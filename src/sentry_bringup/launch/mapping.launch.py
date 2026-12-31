"""采集二维场地地图和大 Yaw 初始位姿"""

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
        # 避免回环修正触发实时二维栅格重置
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'lio.launch.py')),
            launch_arguments={'navigation': 'false', 'loop_enabled': 'false'}.items(),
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
