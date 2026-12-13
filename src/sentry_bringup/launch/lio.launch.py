"""启动 MID-360 激光惯性里程计"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_bringup'))
    config = share / 'config' / 'lio.yaml'
    params = yaml.safe_load(config.read_text(encoding='utf-8'))
    driver = params['mid360_driver_node']['ros__parameters']
    if driver['is_topic_name_with_lidar_ip']:
        raise ValueError('基础 LIO 仅支持单雷达固定话题')
    inputs = {key: driver[key] for key in ('lidar_topic', 'imu_topic', 'lidar_frame', 'imu_frame')}
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='true'),
        DeclareLaunchArgument('backend', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        Node(
            package='mid360_driver', executable='mid360_driver_node',
            parameters=[str(config)], output='screen',
            condition=IfCondition(LaunchConfiguration('driver')),
            on_exit=Shutdown(reason='MID-360 驱动已退出'),
        ),
        GroupAction(
            condition=IfCondition(LaunchConfiguration('foxglove')),
            actions=[
                # 仅向 Bridge 提供上位机时间，不占用全局 /clock
                ExecuteProcess(cmd=[
                    'ros2', 'topic', 'pub', '/foxglove/clock', 'rosgraph_msgs/msg/Clock',
                    '{clock: now}', '--rate', '100', '--print', '0',
                    '--qos-depth', '1', '--qos-reliability', 'best_effort',
                ]),
                Node(
                    package='foxglove_bridge', executable='foxglove_bridge', output='screen',
                    parameters=[{'use_sim_time': True}],
                    remappings=[('/clock', '/foxglove/clock')],
                ),
            ],
        ),
        Node(
            package='lio', executable='lio_node', output='screen',
            parameters=[str(config), inputs, {'config_file': str(config)}],
            on_exit=Shutdown(reason='激光惯性里程计已退出'),
        ),
        Node(
            package='lio', executable='backend_node', output='screen',
            condition=IfCondition(LaunchConfiguration('backend')),
            parameters=[str(config), {
                'imu_frame': driver['imu_frame'],
                'timeout_s': params['lio']['ros__parameters']['timeout_s'],
            }],
        ),
    ])
