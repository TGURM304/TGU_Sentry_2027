"""启动自身状态管理、机械模型 TF、下位机通信和 Foxglove Bridge"""

from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_robot_model(context, bringup_dir):
    config_file = LaunchConfiguration('config_file').perform(context)
    config = yaml.safe_load(Path(config_file).read_text(encoding='utf-8'))
    parameters = {}
    for key in ('/**', 'robot_state', '/robot_state'):
        parameters.update(config.get(key, {}).get('ros__parameters', {}))
    publish_tf = parameters.get('publish_tf', False)
    if not isinstance(publish_tf, bool):
        raise ValueError('publish_tf 必须为布尔值 true 或 false')
    if not publish_tf:
        return []

    config_dir = bringup_dir / 'config'
    description = (bringup_dir / 'urdf' / 'sentry.urdf').read_text(encoding='utf-8')
    preview_joints = (config_dir / 'robot_model_joint_states.yaml').read_text(encoding='utf-8')
    preview_joint_states = LaunchConfiguration('preview_joint_states')
    joint_states_topic = IfElseSubstitution(
        preview_joint_states, '/robot_model_preview/joint_states', '/joint_states')
    return [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[str(config_dir / 'robot_model.yaml'), {
                'robot_description': ParameterValue(description, value_type=str),
            }],
            remappings=[('joint_states', joint_states_topic)],
        ),
        # 显式开启时使用配置中的草稿角度预览完整模型
        ExecuteProcess(
            cmd=[
                'ros2', 'topic', 'pub', '/robot_model_preview/joint_states', 'sensor_msgs/msg/JointState',
                preview_joints, '--rate', '10', '--print', '0',
                '--node-name', 'robot_model_preview_joints',
            ],
            condition=IfCondition(preview_joint_states),
            output='screen',
        ),
    ]


def generate_launch_description():
    bringup_dir = Path(get_package_share_directory('sentry_bringup'))
    config_dir = bringup_dir / 'config'
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=str(config_dir / 'robot_state.yaml')),
        DeclareLaunchArgument(
            'host_comm_config', default_value=str(config_dir / 'host_comm.yaml')),
        DeclareLaunchArgument('start_host_comm', default_value='true'),
        DeclareLaunchArgument('start_foxglove', default_value='true'),
        DeclareLaunchArgument('preview_joint_states', default_value='false'),
        Node(
            package='host_comm', executable='host_comm_node', name='host_comm', output='screen',
            parameters=[LaunchConfiguration('host_comm_config')],
            condition=IfCondition(LaunchConfiguration('start_host_comm')),
        ),
        Node(
            package='robot_state', executable='robot_state_node', name='robot_state', output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
        OpaqueFunction(function=launch_robot_model, kwargs={'bringup_dir': bringup_dir}),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge',
            name='foxglove_bridge', output='screen',
            condition=IfCondition(LaunchConfiguration('start_foxglove')),
        ),
    ])
