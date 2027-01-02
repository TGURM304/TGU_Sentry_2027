"""启动 MID-360 激光惯性里程计"""

import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


sys.path.insert(0, str(Path(__file__).parent))
from launch_utils import create_nodes, load_config


def model_nodes(context):
    config = load_config(LaunchConfiguration('sentry_config').perform(context))
    selected = ['host_comm_node', 'robot_state_publisher', 'robot_model_preview']
    # 导航与跟踪控制器启用时一并启动运动控制节点，补齐底盘指令下发链路
    enabled = lambda name: context.launch_configurations.get(name, 'true').lower() in ('true', '1', 'yes')
    if all(enabled(name) for name in ('backend', 'world_model', 'navigation', 'controller')):
        selected.append('motion_control_node')
    return create_nodes(config, tuple(selected))


def generate_launch_description():
    share = Path(get_package_share_directory('sentry_bringup'))
    config = share / 'config' / 'lio.yaml'
    params = yaml.safe_load(config.read_text(encoding='utf-8'))
    driver = params['mid360_driver_node']['ros__parameters']
    if driver['is_topic_name_with_lidar_ip']:
        raise ValueError('基础 LIO 仅支持单雷达固定话题')
    inputs = {key: driver[key] for key in ('lidar_topic', 'imu_topic', 'lidar_frame', 'imu_frame')}
    lio = params['lio']['ros__parameters']
    backend = params['backend']['ros__parameters']
    world = params['world_model']['ros__parameters']
    use_static = ParameterValue(LaunchConfiguration('static_map'), value_type=bool)
    body_radius = min(*world['body_max'][:2], *(-v for v in world['body_min'][:2]))
    mapping = {
        'imu_frame': driver['imu_frame'],
        'lidar_origin': lio['algorithm']['sensor']['body_from_lidar']['translation'],
        'base_from_imu': lio['base_from_imu'],
        'timeout_s': lio['timeout_s'],
    }
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='true'),
        DeclareLaunchArgument('backend', default_value='true'),
        DeclareLaunchArgument('full_mapping', default_value=str(backend['full_mapping']).lower()),
        DeclareLaunchArgument('loop_enabled', default_value=str(backend['loop_enabled']).lower()),
        DeclareLaunchArgument('world_model', default_value='true'),
        DeclareLaunchArgument('static_map', default_value='true'),
        DeclareLaunchArgument('navigation', default_value='true'),
        DeclareLaunchArgument('controller', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        DeclareLaunchArgument('sentry_config', default_value=str(share / 'config' / 'sentry.yaml')),
        DeclareLaunchArgument(
            'robot_model', default_value=str(params['robot_model']['ros__parameters']['enabled']).lower(),
            description='启动下位机通信、关节 TF 与底盘运动控制，与整车同时运行时关闭',
        ),
        OpaqueFunction(function=model_nodes, condition=IfCondition(LaunchConfiguration('robot_model'))),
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
            parameters=[str(config), mapping, {
                'full_mapping': ParameterValue(LaunchConfiguration('full_mapping'), value_type=bool),
                'loop_enabled': ParameterValue(LaunchConfiguration('loop_enabled'), value_type=bool)}],
        ),
        Node(
            package='world_model', executable='world_model_node', output='screen',
            condition=IfCondition(AndSubstitution(
                LaunchConfiguration('backend'), LaunchConfiguration('world_model'))),
            parameters=[str(config), mapping, {
                'occupied_threshold': params['navigation']['ros__parameters']['occupied_threshold'],
                'model_file': str(share / 'urdf' / 'sentry.urdf'),
                'use_static': use_static, 'static_map_yaml': str(share / world['static_map_yaml'])}],
        ),
        Node(
            package='navigation', executable='navigation_node', output='screen',
            condition=IfCondition(AndSubstitution(
                AndSubstitution(LaunchConfiguration('backend'), LaunchConfiguration('world_model')),
                LaunchConfiguration('navigation'))),
            parameters=[str(config), {'timeout_s': lio['timeout_s'], 'body_radius_m': max(0.0, body_radius),
                                      'use_static': use_static}],
        ),
        Node(
            package='navigation', executable='controller_node', output='screen',
            condition=IfCondition(AndSubstitution(
                AndSubstitution(
                    AndSubstitution(LaunchConfiguration('backend'), LaunchConfiguration('world_model')),
                    LaunchConfiguration('navigation')),
                LaunchConfiguration('controller'))),
            parameters=[str(config), {
                'timeout_s': lio['timeout_s'],
                'base_frame_id': lio['base_frame_id'],
                'occupied_threshold': params['navigation']['ros__parameters']['occupied_threshold'],
                'collision_radius_m': params['navigation']['ros__parameters']['recovery']['collision_radius_m'],
            }],
        ),
    ])
