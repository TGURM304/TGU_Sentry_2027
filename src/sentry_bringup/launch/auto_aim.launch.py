"""启动自瞄和 Foxglove Bridge，自瞄节点直接管理相机"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('sentry_bringup')
    config_dir = os.path.join(bringup_dir, 'config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=os.path.join(config_dir, 'auto_aim.yaml')),
        DeclareLaunchArgument(
            'detector_config', default_value=os.path.join(config_dir, 'detector.yaml')),
        DeclareLaunchArgument('start_robot_state', default_value='true'),
        GroupAction(
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'robot_state.launch.py')),
                    launch_arguments={
                        'config_file': os.path.join(config_dir, 'robot_state.yaml'),
                        'start_foxglove': 'false',
                    }.items(),
                ),
            ],
            condition=IfCondition(LaunchConfiguration('start_robot_state')),
            scoped=True,
        ),
        Node(
            package='auto_aim', executable='auto_aim_node', name='auto_aim', output='screen',
            parameters=[LaunchConfiguration('config_file'), {
                'detector_config': LaunchConfiguration('detector_config'),
            }],
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge',
            name='foxglove_bridge', output='screen',
        ),
    ])
