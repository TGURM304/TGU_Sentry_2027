"""启动相机、标定节点和 Foxglove Bridge"""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = Path(get_package_share_directory('sentry_bringup')) / 'config'
    prefix = Path(get_package_prefix('sentry_bringup'))
    workspace = prefix.parent.parent if prefix.name == 'sentry_bringup' else prefix.parent
    config = LaunchConfiguration('config_file')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=str(config_dir / 'camera_calibration.yaml')),
        DeclareLaunchArgument('camera_config_file', default_value=str(config_dir / 'camera.yaml')),
        DeclareLaunchArgument('start_camera', default_value='true'),
        Node(
            package='auto_aim', executable='camera_node', name='camera', output='screen',
            parameters=[LaunchConfiguration('camera_config_file'), config],
            condition=IfCondition(LaunchConfiguration('start_camera')),
        ),
        Node(
            package='tools', executable='camera_calibration_node', name='camera_calibration',
            output='screen', parameters=[config], cwd=str(workspace),
        ),
        Node(
            package='foxglove_bridge', executable='foxglove_bridge',
            name='foxglove_bridge', output='screen',
            parameters=[{'capabilities': ['clientPublish', 'parameters', 'parametersSubscribe',
                                          'services', 'connectionGraph', 'assets']}],
        ),
    ])
