"""验证统一配置、资源路径与各启动入口的节点集合"""

import copy
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'launch'))

from launch_utils import (bringup_share, create_nodes, load_config, node_parameters,
                          resource_path, workspace_root)


class LaunchConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_config(ROOT / 'config' / 'sentry.yaml')
        cls.calibration_config = load_config(ROOT / 'config' / 'camera_calibration.yaml', True)

    def test_shared_parameters_and_paths(self):
        aim = node_parameters(self.config, 'auto_aim')
        calibration = node_parameters(self.calibration_config, 'camera_calibration')
        self.assertNotIn('camera_matrix', calibration)
        self.assertEqual(aim['exposure_us'], self.config['auto_aim']['exposure_us'])
        self.assertEqual(aim['imu_topic'], '/host_comm/imu')
        host = node_parameters(self.config, 'host_comm')
        self.assertEqual(host['imu_frame_id'], aim['imu_frame_id'])
        self.assertEqual(len(host['imu_rotation_matrix']), 9)
        self.assertEqual(calibration['exposure_us'], 10000.0)
        self.assertGreater(aim['gain'], 0.0)
        self.assertGreater(calibration['gain'], 0.0)
        self.assertNotIn('gain', self.config['camera'])
        self.assertNotIn('publish_armor_observations', aim)
        self.assertNotIn('publish_pose_array', aim)
        self.assertIsInstance(aim['rotate_180'], bool)
        self.assertIsInstance(calibration['rotate_180'], bool)
        self.assertIn(aim['enemy_color'], ('red', 'blue'))
        self.assertEqual(aim['delay_time_s'], 0.0)
        self.assertEqual(aim['yaw_offset_rad'], 0.0)
        self.assertEqual(aim['pitch_offset_rad'], 0.0)
        self.assertEqual(aim['detector_device'], 'GPU')
        self.assertEqual(aim['detector_confidence_threshold'], 0.8)
        self.assertTrue(Path(aim['detector_config']).is_file())
        self.assertEqual(
            Path(calibration['image_directory']),
            workspace_root() / 'data/camera_calibration/circles',
        )
        self.assertTrue(Path(resource_path('urdf/sentry.urdf')).is_file())
        self.assertEqual(bringup_share().name, 'sentry_bringup')

    def test_all_entry_points_have_unique_nodes(self):
        expected = {
            'camera_calibration.launch.py': {'camera_calibration', 'foxglove_bridge'},
            'sentry.launch.py': {
                'host_comm', 'robot_state_publisher',
                'motion_control', 'auto_aim', 'foxglove_bridge',
            },
        }
        for filename, wanted in expected.items():
            with self.subTest(filename=filename):
                spec = importlib.util.spec_from_file_location('entry', ROOT / 'launch' / filename)
                entry = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(entry)
                description = entry.generate_launch_description()
                setup = description.entities[-1]
                from launch import LaunchContext
                context = LaunchContext()
                config_name = ('camera_calibration.yaml' if filename ==
                                                            'camera_calibration.launch.py' else 'sentry.yaml')
                context.launch_configurations['config_file'] = str(ROOT / 'config' / config_name)
                if filename == 'camera_calibration.launch.py':
                    context.launch_configurations['start_camera'] = 'false'
                actions = setup.execute(context)
                names = [
                    action._Node__node_name
                    for action in actions
                    if hasattr(action, '_Node__node_name')
                ]
                self.assertEqual(set(names), wanted)
                self.assertEqual(len(names), len(wanted))

    def test_single_module_selection_from_sentry_entry(self):
        config = copy.deepcopy(self.config)
        for name in config['common']['nodes']:
            config['common']['nodes'][name] = name in ('host_comm_node', 'foxglove_bridge')
        with tempfile.TemporaryDirectory() as directory:
            config_file = Path(directory) / 'sentry.yaml'
            config_file.write_text(yaml.safe_dump(config), encoding='utf-8')
            spec = importlib.util.spec_from_file_location(
                'entry', ROOT / 'launch' / 'sentry.launch.py',
            )
            entry = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(entry)
            from launch import LaunchContext
            context = LaunchContext()
            context.launch_configurations['config_file'] = str(config_file)
            actions = entry.generate_launch_description().entities[-1].execute(context)
            names = [
                action._Node__node_name
                for action in actions
                if hasattr(action, '_Node__node_name')
            ]
            self.assertEqual(names, ['host_comm', 'foxglove_bridge'])

    def test_initial_calibration_without_intrinsics(self):
        config = copy.deepcopy(self.calibration_config)
        calibration = node_parameters(config, 'camera_calibration')
        for key in ('calibration_width', 'calibration_height',
                    'camera_matrix', 'distortion_coefficients'):
            self.assertNotIn(key, calibration)
        self.assertEqual(len(create_nodes(config, ('camera_calibration_node',))), 1)
        with tempfile.TemporaryDirectory() as directory:
            config_file = Path(directory) / 'camera_calibration.yaml'
            for key in ('calibration_width', 'calibration_height',
                        'camera_matrix', 'distortion_coefficients'):
                del config['camera'][key]
            config_file.write_text(yaml.safe_dump(config), encoding='utf-8')
            self.assertEqual(len(create_nodes(load_config(config_file, True),
                                              ('camera_calibration_node',))), 1)

            config['camera']['camera_matrix'] = [1.0] * 9
            config_file.write_text(yaml.safe_dump(config), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, '内参'):
                load_config(config_file, True)

            daily = copy.deepcopy(self.config)
            daily['camera'].update(calibration_width=0, calibration_height=0,
                                   camera_matrix=[], distortion_coefficients=[])
            config_file.write_text(yaml.safe_dump(daily), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, '内参'):
                create_nodes(load_config(config_file), ('auto_aim_node',))

    def test_lio_model_uses_sentry_feedback(self):
        from launch import LaunchContext
        from launch.actions import OpaqueFunction
        spec = importlib.util.spec_from_file_location('lio_entry', ROOT / 'launch' / 'lio.launch.py')
        entry = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(entry)
        setup = next(action for action in entry.generate_launch_description().entities
                     if isinstance(action, OpaqueFunction))
        context = LaunchContext()
        context.launch_configurations.update(
            sentry_config=str(ROOT / 'config' / 'sentry.yaml'), robot_model='true')
        self.assertTrue(setup.condition.evaluate(context))
        actions = setup.execute(context)
        self.assertEqual([node._Node__node_name for node in actions],
                         ['host_comm', 'robot_state_publisher', 'motion_control'])
        context.launch_configurations['navigation'] = 'false'
        mapping_actions = setup.execute(context)
        self.assertEqual([node._Node__node_name for node in mapping_actions],
                         ['host_comm', 'robot_state_publisher'])
        context.launch_configurations['robot_model'] = 'false'
        self.assertFalse(setup.condition.evaluate(context))

    def test_switches_and_validation(self):
        config = copy.deepcopy(self.config)
        config['common']['nodes']['auto_aim_node'] = False
        actions = create_nodes(config, ('auto_aim_node', 'foxglove_bridge'))
        self.assertEqual(len(actions), 1)
        config['common']['nodes']['auto_aim_node'] = True

        config['common']['nodes']['robot_model_preview'] = True
        actions = create_nodes(
            config, ('robot_state_publisher', 'robot_model_preview'),
        )
        self.assertEqual(len(actions), 2)
        self.assertEqual(type(actions[1]).__name__, 'ExecuteProcess')

        config['common']['nodes']['auto_aim_node'] = 'true'
        with tempfile.TemporaryDirectory() as directory:
            config_file = Path(directory) / 'sentry.yaml'
            config_file.write_text(yaml.safe_dump(config), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'auto_aim_node'):
                load_config(config_file)

            config['common']['nodes']['auto_aim_node'] = True
            config['auto_aim']['enemy_color'] = 'green'
            config_file.write_text(yaml.safe_dump(config), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'enemy_color'):
                load_config(config_file)

            config['auto_aim']['enemy_color'] = 'red'
            config['camera']['rotate_180'] = 'true'
            config_file.write_text(yaml.safe_dump(config), encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'rotate_180'):
                load_config(config_file)


if __name__ == '__main__':
    unittest.main()
