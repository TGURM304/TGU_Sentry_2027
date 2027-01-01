"""启动 MID-360 激光惯性里程计"""

from pathlib import Path
from xml.etree import ElementTree

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def model_preview(share):
    description = (share / 'urdf' / 'sentry.urdf').read_text(encoding='utf-8')
    joints = [joint.attrib['name'] for joint in ElementTree.fromstring(description).findall('joint')
              if joint.attrib['type'] != 'fixed']
    topic = '/robot_model_preview/joint_states'
    message = yaml.safe_dump({'header': 'auto', 'name': joints, 'position': [0.0] * len(joints)})
    return [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
            remappings=[('joint_states', topic)], output='screen',
        ),
        ExecuteProcess(cmd=[
            'ros2', 'topic', 'pub', topic, 'sensor_msgs/msg/JointState', message,
            '--rate', '10', '--print', '0', '--node-name', 'robot_model_preview_joints',
        ]),
    ]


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
        DeclareLaunchArgument('robot_state', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        *(model_preview(share) if params['robot_model']['ros__parameters']['enabled'] else []),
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
            package='robot_state', executable='robot_state_node', output='screen',
            condition=IfCondition(LaunchConfiguration('robot_state')),
            parameters=[str(config), {'base_frame_id': params['lio']['ros__parameters']['base_frame_id']}],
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
                AndSubstitution(LaunchConfiguration('robot_state'), LaunchConfiguration('navigation')))),
            parameters=[str(config), {'timeout_s': lio['timeout_s'], 'body_radius_m': max(0.0, body_radius),
                                      'use_static': use_static}],
        ),
    ])
