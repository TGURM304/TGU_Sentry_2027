"""加载整车与标定配置并构造各入口使用的节点"""

import math
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SECTIONS = (
    'common', 'camera', 'host_comm', 'robot_state', 'robot_state_publisher',
    'robot_model_preview', 'auto_aim', 'detector', 'motion_control',
)
CALIBRATION_SECTIONS = ('common', 'camera', 'camera_calibration', 'foxglove')
NODES = (
    'host_comm_node', 'robot_state_node', 'robot_state_publisher', 'auto_aim_node',
    'motion_control_node', 'robot_model_preview', 'foxglove_bridge',
)
CALIBRATION_NODES = ('camera_calibration_node', 'foxglove_bridge')


def bringup_share():
    return Path(get_package_share_directory('sentry_bringup'))


def workspace_root():
    prefix = Path(get_package_prefix('sentry_bringup'))
    return prefix.parent.parent if prefix.name == 'sentry_bringup' else prefix.parent


def _check_ros_value(group, key, value):
    if isinstance(value, (bool, int, float, str)):
        return
    if isinstance(value, list) and value and all(
            type(item) is type(value[0]) and isinstance(item, (bool, int, float, str))
            for item in value
    ):
        return
    raise ValueError(f'{group}.{key} 必须是 ROS 参数支持的单值或同类型非空数组')


def _require(config, group, key, expected):
    value = config[group].get(key)
    if type(value) is not expected:
        raise ValueError(f'{group}.{key} 缺失或类型错误，要求 {expected.__name__}')
    return value


def load_config(path, calibration=False):
    sections = CALIBRATION_SECTIONS if calibration else SECTIONS
    expected_nodes = CALIBRATION_NODES if calibration else NODES
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(config, dict) or set(config) != set(sections):
        raise ValueError(f'配置必须包含这些分组: {", ".join(sections)}')
    for section in sections:
        if not isinstance(config[section], dict):
            raise ValueError(f'{section} 必须是映射')

    common = config['common']
    nodes = common.get('nodes')
    if not isinstance(nodes, dict) or set(nodes) != set(expected_nodes):
        raise ValueError('common.nodes 必须列出全部节点开关')
    for name in expected_nodes:
        _require({'nodes': nodes}, 'nodes', name, bool)
    _require(config, 'common', 'use_sim_time', bool)
    _require(config, 'common', 'camera_frame_id', str)
    if not calibration:
        _require(config, 'common', 'imu_frame_id', str)

    _require(config, 'camera', 'serial_number', str)
    camera = config['camera']
    width = camera.get('calibration_width', 0)
    height = camera.get('calibration_height', 0)
    matrix = camera.get('camera_matrix', [])
    distortion = camera.get('distortion_coefficients', [])
    if (type(width) is not int or type(height) is not int or
            type(matrix) is not list or type(distortion) is not list):
        raise ValueError('camera 内参类型错误')
    if width != 0 or height != 0 or matrix or distortion:
        if (width <= 0 or height <= 0 or len(matrix) != 9 or len(distortion) != 5 or
                any(type(value) is not float for value in matrix + distortion) or
                not all(math.isfinite(value) for value in matrix + distortion) or
                matrix[0] <= 0 or matrix[4] <= 0 or matrix[8] != 1.0):
            raise ValueError('camera 内参必须全部留空或填写有效的分辨率、矩阵和五个畸变系数')
    if calibration:
        _require(config, 'foxglove', 'calibration_capabilities', list)
        _require(config, 'camera_calibration', 'exposure_us', float)
        _require(config, 'camera_calibration', 'gain', float)
        _require(config, 'camera_calibration', 'frame_rate', float)
    else:
        _require(config, 'robot_state', 'publish_tf', bool)
        _require(config, 'detector', 'model_config', str)
        _require(config, 'detector', 'device', str)
        _require(config, 'detector', 'confidence_threshold', float)
        _require(config, 'detector', 'nms_threshold', float)
        _require(config, 'auto_aim', 'exposure_us', float)
        _require(config, 'auto_aim', 'gain', float)
        _require(config, 'auto_aim', 'frame_rate', float)
        for name in ('name', 'position'):
            _require(config, 'robot_model_preview', name, list)
        if len(config['robot_model_preview']['name']) != len(
                config['robot_model_preview']['position']
        ):
            raise ValueError('模型预览的关节名称与角度数量必须相同')

    for section in sections:
        for key, value in config[section].items():
            if section == 'common' and key == 'nodes':
                continue
            if section == 'camera' and key in ('camera_matrix', 'distortion_coefficients') and not value:
                continue
            _check_ros_value(section, key, value)
    return config


def resource_path(relative):
    path = Path(relative)
    if not path.is_absolute():
        path = bringup_share() / path
    path = path.resolve()
    if not path.is_file():
        raise ValueError(f'资源文件不存在: {path}')
    return str(path)


def node_parameters(config, section):
    common = config['common']
    parameters = {'use_sim_time': common['use_sim_time']}
    if section in ('auto_aim', 'camera_calibration'):
        parameters.update(config['camera'])
        if not config['camera'].get('camera_matrix'):
            for key in ('calibration_width', 'calibration_height',
                        'camera_matrix', 'distortion_coefficients'):
                parameters.pop(key, None)
        parameters['camera_frame_id'] = common['camera_frame_id']
    if section in ('host_comm', 'robot_state', 'auto_aim'):
        parameters['imu_frame_id'] = common['imu_frame_id']
    parameters.update(config[section])
    if section == 'auto_aim':
        parameters['detector_config'] = resource_path(config['detector']['model_config'])
        parameters['detector_device'] = config['detector']['device']
        parameters['detector_confidence_threshold'] = config['detector']['confidence_threshold']
        parameters['detector_nms_threshold'] = config['detector']['nms_threshold']
        parameters['detector_corner_refine_enabled'] = config['detector'].get('corner_refine_enabled', True)
        parameters['detector_corner_refine_threshold'] = config['detector'].get('corner_refine_threshold', 150)
    if section == 'camera_calibration':
        directory = Path(parameters['image_directory'])
        if not directory.is_absolute():
            directory = workspace_root() / directory
        parameters['image_directory'] = str(directory.resolve())
    return parameters


def create_nodes(config, selected, start_camera=True):
    enabled = config['common']['nodes']
    active = set(selected) & {name for name, value in enabled.items() if value}
    if 'auto_aim_node' in active and 'camera_calibration_node' in active:
        raise ValueError('自瞄和标定不能同时占用相机')
    if 'auto_aim_node' in active and not config['camera'].get('camera_matrix'):
        raise ValueError('启动自瞄前请先填写 camera 标定内参')

    actions = []
    for name, package, executable, section, node_name in (
            ('host_comm_node', 'host_comm', 'host_comm_node', 'host_comm', 'host_comm'),
            ('robot_state_node', 'robot_state', 'robot_state_node', 'robot_state', 'robot_state'),
    ):
        if name in active:
            actions.append(Node(
                package=package, executable=executable, name=node_name, output='screen',
                parameters=[node_parameters(config, section)],
            ))

    if ('robot_state_publisher' in active and
            config['robot_state']['publish_tf']):
        preview = 'robot_model_preview' in active
        description = Path(resource_path('urdf/sentry.urdf')).read_text(encoding='utf-8')
        parameters = node_parameters(config, 'robot_state_publisher')
        parameters['robot_description'] = ParameterValue(description, value_type=str)
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[parameters],
            remappings=[('joint_states', '/robot_model_preview/joint_states'
            if preview else '/joint_states')],
        ))
        if preview:
            message = yaml.safe_dump(config['robot_model_preview'], default_flow_style=True)
            actions.append(ExecuteProcess(
                cmd=[
                    'ros2', 'topic', 'pub', '/robot_model_preview/joint_states',
                    'sensor_msgs/msg/JointState', message, '--rate', '10',
                    '--print', '0', '--node-name', 'robot_model_preview_joints',
                ],
                output='screen',
            ))

    for name, package, executable, section, node_name in (
            ('motion_control_node', 'motion_control', 'motion_control_node',
             'motion_control', 'motion_control'),
            ('auto_aim_node', 'auto_aim', 'auto_aim_node', 'auto_aim', 'auto_aim'),
            ('camera_calibration_node', 'tools', 'camera_calibration_node',
             'camera_calibration', 'camera_calibration'),
    ):
        if name not in active:
            continue
        parameters = node_parameters(config, section)
        if name == 'camera_calibration_node':
            parameters['start_camera'] = start_camera
        actions.append(Node(
            package=package, executable=executable, name=node_name, output='screen',
            parameters=[parameters],
        ))

    if 'foxglove_bridge' in active:
        parameters = {'use_sim_time': config['common']['use_sim_time']}
        if 'camera_calibration_node' in selected:
            parameters['capabilities'] = config['foxglove']['calibration_capabilities']
        actions.append(Node(
            package='foxglove_bridge', executable='foxglove_bridge',
            name='foxglove_bridge', output='screen', parameters=[parameters],
        ))
    return actions


def launch_description(selected, calibration=False):
    def setup(context):
        config = load_config(LaunchConfiguration('config_file').perform(context), calibration)
        start_camera = True
        if calibration:
            value = LaunchConfiguration('start_camera').perform(context).lower()
            if value not in ('true', 'false', '1', '0', 'yes', 'no'):
                raise ValueError('start_camera 必须为布尔值')
            start_camera = value in ('true', '1', 'yes')
        return create_nodes(config, selected, start_camera)

    arguments = [
        DeclareLaunchArgument(
            'config_file', default_value=str(bringup_share() / 'config' /
                                             ('camera_calibration.yaml' if calibration else 'sentry.yaml')),
        ),
    ]
    if calibration:
        arguments.append(DeclareLaunchArgument('start_camera', default_value='true'))
    return LaunchDescription([*arguments, OpaqueFunction(function=setup)])
