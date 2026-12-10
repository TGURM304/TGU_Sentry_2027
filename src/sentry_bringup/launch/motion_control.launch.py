from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    bringup = Path(get_package_share_directory('sentry_bringup'))
    config = bringup / 'config'
    launch = bringup / 'launch'
    robot_description = (bringup / 'urdf' / 'sentry.urdf').read_text(encoding='utf-8')

    return LaunchDescription([
        DeclareLaunchArgument('start_robot_state', default_value='true'),
        DeclareLaunchArgument('start_foxglove', default_value='true'),
        DeclareLaunchArgument(
            'host_comm_config', default_value=str(config / 'host_comm.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch / 'robot_state.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_robot_state')),
            launch_arguments={
                'start_foxglove': 'false',
                'host_comm_config': LaunchConfiguration('host_comm_config'),
            }.items()),
        Node(
            package='motion_control',
            executable='motion_control_node',
            name='motion_control',
            output='screen',
            parameters=[str(config / 'motion_control.yaml'), {
                'robot_description': ParameterValue(robot_description, value_type=str),
            }]),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_foxglove'))),
    ])
