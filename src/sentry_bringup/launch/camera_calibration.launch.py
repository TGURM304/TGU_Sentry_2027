"""独立启动相机标定和可视化"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from launch_utils import launch_description


def generate_launch_description():
    return launch_description(
        ('camera_calibration_node', 'foxglove_bridge'), calibration=True,
    )
