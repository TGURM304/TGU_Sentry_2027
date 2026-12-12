"""统一启动整车状态监控和软件诊断"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from launch_utils import launch_description


def generate_launch_description():
    return launch_description((
        'host_comm_node', 'robot_state_node', 'robot_state_publisher',
        'motion_control_node', 'auto_aim_node', 'robot_model_preview',
        'foxglove_bridge',
    ))
