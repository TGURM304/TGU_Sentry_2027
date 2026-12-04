"""Robot bringup entry point; localization is the currently integrated subsystem."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_dir = get_package_share_directory('sentry_bringup')
    return LaunchDescription([
        # Included launch arguments (backend and config paths) are exposed
        # by this entry point and retain their values from the command line.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'localization.launch.py'))),
    ])
