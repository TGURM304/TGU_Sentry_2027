"""使用独立编码器和伪终端验证 ROS 节点入口"""

import binascii
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import tempfile
import time
import unittest

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from interfaces.msg import ConnectionState, GimbalAngleRequest, MotionRequest
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState

EXECUTABLE = os.environ['HOST_COMM_TEST_EXECUTABLE']


def imu_frame(timestamp, *, invalid=False, orientation=(1.0, 0.0, 0.0, 0.0)):
    accel = (float('nan') if invalid else 1.0, 2.0, 3.0)
    gyro = (4.0, 5.0, 6.0)
    payload = struct.pack('<I10f', timestamp, *accel, *gyro, *orientation)
    data = struct.pack('<HH', 0x101, len(payload)) + payload
    return b'\xa5\x5a' + data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))


def gimbal_frame(timestamp, angles=(0.4, -0.3, 0.2)):
    payload = struct.pack('<I3f', timestamp, *angles)
    assert len(payload) == 16
    data = struct.pack('<HH', 0x102, len(payload)) + payload
    return b'\xa5\x5a' + data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))


class HostCommNodeTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.device = Path(self.directory.name) / 'serial'
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('host_comm_node_test')
        self.addCleanup(self.node.destroy_node)
        self.samples = []
        self.joints = []
        self.report = None
        self.connection = None
        self.node.create_subscription(
            Imu, '/host_comm/imu', self.samples.append, qos_profile_sensor_data)
        self.node.create_subscription(
            JointState, '/host_comm/joint_states', self.joints.append, qos_profile_sensor_data)
        self.node.create_subscription(
            DiagnosticArray, '/host_comm/status', self.on_status, 5)
        self.node.create_subscription(
            ConnectionState, '/host_comm/connection', self.on_connection, 5)

    def on_status(self, message):
        self.report = message.status[0]

    def on_connection(self, message):
        self.connection = message

    def values(self):
        return {item.key: item.value for item in self.report.values}

    def attach_device(self):
        master, slave = pty.openpty()
        self.device.unlink(missing_ok=True)
        self.device.symlink_to(os.ttyname(slave))
        os.close(slave)
        stream = os.fdopen(master, 'wb', buffering=0)
        self.addCleanup(stream.close)
        return stream

    def start_node(self, extra_parameters=()):
        log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(log.close)
        command = [
            EXECUTABLE, '--ros-args',
            '-p', f'device:={self.device}',
            '-p', 'imu_frame_id:=test_imu',
            '-p', 'poll_period_ms:=2',
            '-p', 'status_period_ms:=20',
            '-p', 'reconnect_period_ms:=100',
            '-p', 'imu_timeout_ms:=150',
            *extra_parameters,
        ]
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
        self.addCleanup(self.stop_node, process)
        return process

    @staticmethod
    def stop_node(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def wait(self, condition):
        deadline = time.monotonic() + 6
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if condition():
                return
        self.fail(f'Timed out; diagnostics were {self.report}')

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_connected(self, sessions='1'):
        self.wait(lambda: self.report is not None
                          and self.values()['connected'] == '1'
                          and self.values()['sessions'] == sessions
                          and self.connection is not None
                          and self.connection.connected
                          and self.connection.session_id != 0
                          and self.node.count_publishers('/host_comm/imu') == 1)

    def test_fragmented_imu_crc_invalid_data_and_timeout(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        self.assertEqual(self.report.level, DiagnosticStatus.WARN)
        self.assertEqual(self.report.message, 'Waiting for first valid IMU')

        frame = imu_frame(42)
        master.write(frame[:15])
        self.spin_for(0.03)
        self.assertEqual(len(self.samples), 0)
        master.write(frame[15:])
        self.wait(lambda: len(self.samples) == 1)

        sample = self.samples[0]
        self.assertEqual(sample.header.frame_id, 'test_imu')
        self.assertGreater(sample.header.stamp.sec, 0)
        self.assertEqual(sample.linear_acceleration.x, 1.0)
        self.assertEqual(sample.angular_velocity.z, 6.0)
        self.assertEqual(sample.orientation_covariance[0], 0.0)
        self.assertEqual(sample.orientation.w, 1.0)
        self.assertEqual(sample.orientation.x, 0.0)
        self.assertEqual(sample.orientation.y, 0.0)
        self.assertEqual(sample.orientation.z, 0.0)

        damaged = bytearray(imu_frame(43))
        damaged[-1] ^= 1
        master.write(damaged + imu_frame(44))
        self.wait(lambda: len(self.samples) == 2
                          and self.values()['bad_crc'] == '1')

        master.write(imu_frame(45, invalid=True))
        self.wait(lambda: self.values()['invalid_imu'] == '1')
        self.wait(lambda: self.report.level == DiagnosticStatus.STALE)
        self.assertEqual(len(self.samples), 2)
        self.assertEqual(self.values()['last_mcu_timestamp_ms'], '44')
        self.assertEqual(self.values()['imu_stamp_source'], 'host_receive_time')

    def test_quaternion_mapping_normalization_and_invalid_orientation(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        cases = (
            ((1.0, 2.0, 3.0, 4.0), True),
            ((0.0, 0.0, 0.0, 0.0), False),
            ((float('nan'), 0.0, 0.0, 0.0), False),
            ((float('inf'), 0.0, 0.0, 0.0), False),
            ((-1.0, 0.0, 0.0, 0.0), True),
        )
        for index, (orientation, valid) in enumerate(cases, 1):
            with self.subTest(orientation=orientation):
                master.write(imu_frame(index, orientation=orientation))
                self.wait(lambda: len(self.samples) == index)
                sample = self.samples[-1]
                result = sample.orientation
                self.assertEqual(sample.linear_acceleration.x, 1.0)
                self.assertEqual(sample.angular_velocity.z, 6.0)
                if valid:
                    norm = math.sqrt(sum(value * value for value in orientation))
                    self.assertEqual(sample.orientation_covariance[0], 0.0)
                    for value, expected in zip(
                            (result.w, result.x, result.y, result.z), orientation):
                        self.assertAlmostEqual(value, expected / norm)
                else:
                    self.assertEqual(sample.orientation_covariance[0], -1.0)
                    self.assertEqual((result.w, result.x, result.y, result.z),
                                     (1.0, 0.0, 0.0, 0.0))

    def test_missing_device_and_reconnect_clear_partial_frame(self):
        self.start_node()
        self.wait(lambda: self.report is not None
                          and self.report.level == DiagnosticStatus.ERROR
                          and self.connection is not None
                          and not self.connection.connected)

        master = self.attach_device()
        self.wait_connected()
        first_session = self.values()['session_id']
        self.assertEqual(self.connection.session_id, int(first_session))
        frame = imu_frame(90)
        master.write(frame[:20])
        self.spin_for(0.03)
        master.close()
        self.wait(lambda: self.report.level == DiagnosticStatus.ERROR
                          and not self.connection.connected)

        master = self.attach_device()
        self.wait_connected('2')
        self.assertNotEqual(self.values()['session_id'], first_session)
        self.assertEqual(self.connection.session_id, int(self.values()['session_id']))
        self.assertNotIn('last_mcu_timestamp_ms', self.values())
        master.write(frame[20:] + imu_frame(91))
        self.wait(lambda: len(self.samples) == 1
                          and self.values().get('last_mcu_timestamp_ms') == '91')

    def test_gimbal_feedback_maps_angles_and_rejects_invalid_data(self):
        master = self.attach_device()
        self.start_node(('-p', 'big_yaw_feedback_available:=true'))
        self.wait_connected()
        # 旧版 36 字节载荷必须拒收，防止将旧字段误解释为关节角
        old_payload = struct.pack('<I8f', 98, 1.0, 0.0, 0.0, 0.0, 0.5, 0.4, -0.3, 0.2)
        old_data = struct.pack('<HH', 0x102, len(old_payload)) + old_payload
        master.write(b'\xa5\x5a' + old_data + struct.pack('<H', binascii.crc_hqx(old_data, 0xffff)))
        self.wait(lambda: self.values()['bad_length'] == '1')
        self.assertEqual(len(self.joints), 0)
        frame = gimbal_frame(100)
        master.write(imu_frame(99) + frame[:10])
        self.spin_for(0.02)
        self.assertEqual(len(self.joints), 0)
        master.write(frame[10:])
        self.wait(lambda: len(self.joints) == 1)
        self.assertEqual(self.joints[0].name, ['chassis_joint', 'small_yaw_joint', 'pitch_joint'])
        for actual, expected in zip(self.joints[0].position, [0.4, -0.3, 0.2]):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(len(self.joints[0].velocity), 0)
        self.assertEqual(len(self.joints[0].effort), 0)
        self.assertGreater(self.joints[0].header.stamp.sec, 0)
        master.write(gimbal_frame(101, angles=(0.0, float('nan'), 0.0)))
        self.wait(lambda: len(self.joints) == 2 and self.values()['invalid_joint_values'] == '1')
        self.assertEqual(self.joints[1].name, ['chassis_joint', 'pitch_joint'])
        self.assertEqual(list(self.joints[1].position), [0.0, 0.0])
        self.assertEqual(self.values()['last_gimbal_timestamp_ms'], '101')
        self.assertEqual(self.values()['joint_stamp_source'], 'host_receive_time')
        self.assertEqual(len(self.samples), 1)

    def test_rejects_invalid_parameters(self):
        cases = (
            ('poll_period_ms:=0', 'poll_period_ms must be positive'),
            ("imu_frame_id:=''", 'device and imu_frame_id must be nonempty'),
            ('baud_rate:=12345', 'unsupported baud_rate'),
        )
        for parameter, expected_error in cases:
            with self.subTest(parameter=parameter):
                result = subprocess.run(
                    [EXECUTABLE, '--ros-args', '-p', parameter],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    timeout=4, env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
                self.assertEqual(result.returncode, 1, result.stdout.decode())
                self.assertIn(expected_error, result.stdout.decode())

    def test_chassis_request_is_encoded_and_gimbal_protocol_remains_unavailable(self):
        self.attach_device()
        self.start_node()
        self.wait_connected()
        publisher = self.node.create_publisher(
            MotionRequest, '/motion_control/request', qos_profile_sensor_data)
        self.wait(lambda: publisher.get_subscription_count() == 1)

        request = MotionRequest()
        current_time = self.node.get_clock().now()
        request.header.stamp = current_time.to_msg()
        request.header.frame_id = 'base_link'
        request.session_id = self.connection.session_id
        request.chassis_valid = True
        request.chassis_expires_at = (current_time + Duration(seconds=0.2)).to_msg()
        request.chassis_velocity.linear.x = 1.0
        request.gimbal_valid = True
        request.gimbal_reference_time = current_time.to_msg()
        request.gimbal_reference_frame_id = 'base_link'
        request.gimbal_expires_at = request.chassis_expires_at
        request.yaw_valid = True
        request.yaw_delta_rad = 0.2
        publisher.publish(request)
        self.wait(lambda: self.values().get('prepared_chassis') == '1'
                          and self.values().get('unsupported_gimbal_requests') == '1')
        self.assertEqual(self.values()['motion_tx_enabled'], '0')
        self.assertEqual(self.values()['tx_frames'], '0')

        request.session_id += 1
        publisher.publish(request)
        self.wait(lambda: self.values().get('rejected_motion') == '2')
        self.assertEqual(self.values()['prepared_chassis'], '1')
        self.assertEqual(self.values()['unsupported_gimbal_requests'], '1')
        self.assertEqual(self.values()['tx_frames'], '0')

        current_time = self.node.get_clock().now()
        request.header.stamp = current_time.to_msg()
        request.session_id = self.connection.session_id
        request.chassis_valid = False
        request.gimbal_valid = True
        request.gimbal_reference_time = current_time.to_msg()
        request.gimbal_expires_at = (current_time + Duration(seconds=0.2)).to_msg()
        request.yaw_delta_rad = 0.3
        publisher.publish(request)
        self.wait(lambda: self.values().get('unsupported_gimbal_requests') == '2')
        self.assertEqual(self.values()['tx_frames'], '0')

    def test_manual_requests_pass_motion_control_and_expire_without_hardware_output(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        first_session = self.connection.session_id

        description = (
            '<robot name="test">'
            '<link name="base_link"/><link name="chassis"/>'
            '<link name="small_yaw"/><link name="pitch"/>'
            '<joint name="chassis_joint" type="continuous">'
            '<parent link="base_link"/><child link="chassis"/></joint>'
            '<joint name="small_yaw_joint" type="continuous">'
            '<parent link="base_link"/><child link="small_yaw"/></joint>'
            '<joint name="pitch_joint" type="revolute">'
            '<parent link="small_yaw"/><child link="pitch"/>'
            '<limit lower="-0.35" upper="0.65" effort="1" velocity="1"/>'
            '</joint></robot>'
        )
        parameters = Path(self.directory.name) / 'motion_control.yaml'
        parameters.write_text(
            'motion_control:\n  ros__parameters:\n    robot_description: >-\n'
            f'      {description}\n', encoding='utf-8')
        executable = Path(get_package_prefix('motion_control')) / (
            'lib/motion_control/motion_control_node')
        log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(log.close)
        motion = subprocess.Popen(
            [str(executable), '--ros-args', '--params-file', str(parameters),
             '-p', 'status_period_ms:=50'],
            stdout=log, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
        self.addCleanup(self.stop_node, motion)

        outputs = []
        self.node.create_subscription(
            MotionRequest, '/motion_control/request', outputs.append,
            qos_profile_sensor_data)
        chassis_publisher = self.node.create_publisher(
            TwistStamped, '/motion_control/cmd_vel', qos_profile_sensor_data)
        gimbal_publisher = self.node.create_publisher(
            GimbalAngleRequest, '/motion_control/gimbal_delta',
            qos_profile_sensor_data)
        self.wait(lambda: chassis_publisher.get_subscription_count() == 1
                          and gimbal_publisher.get_subscription_count() == 1
                          and any(output.session_id == first_session for output in outputs))

        chassis = TwistStamped()
        chassis.header.stamp = self.node.get_clock().now().to_msg()
        chassis.header.frame_id = 'base_link'
        chassis.twist.linear.x = 0.4
        chassis.twist.angular.z = 0.2
        chassis_publisher.publish(chassis)
        self.wait(lambda: any(output.session_id == first_session
                              and output.chassis_valid and not output.gimbal_valid
                              and abs(output.chassis_velocity.linear.x - 0.4) < 1e-6
                              for output in outputs)
                          and self.report is not None
                          and int(self.values()['prepared_chassis']) > 0)

        gimbal = GimbalAngleRequest()
        gimbal.header.stamp = self.node.get_clock().now().to_msg()
        gimbal.header.frame_id = 'base_link'
        gimbal.yaw_valid = True
        gimbal.pitch_valid = True
        gimbal.yaw_delta_rad = 0.1
        gimbal.pitch_delta_rad = -0.05
        gimbal_publisher.publish(gimbal)
        self.wait(lambda: any(output.session_id == first_session
                              and output.gimbal_valid
                              and output.gimbal_reference_time == gimbal.header.stamp
                              and output.yaw_valid and output.pitch_valid
                              and abs(output.yaw_delta_rad - 0.1) < 1e-6
                              and abs(output.pitch_delta_rad + 0.05) < 1e-6
                              for output in outputs)
                          and int(self.values()['unsupported_gimbal_requests']) > 0)
        self.assertEqual(self.values()['motion_tx_enabled'], '0')
        self.assertEqual(self.values()['tx_frames'], '0')

        self.wait(lambda: outputs
                          and outputs[-1].session_id == first_session
                          and not outputs[-1].chassis_valid
                          and not outputs[-1].gimbal_valid)
        master.close()
        self.wait(lambda: self.connection is not None
                          and not self.connection.connected
                          and outputs and outputs[-1].session_id == 0
                          and not outputs[-1].chassis_valid
                          and not outputs[-1].gimbal_valid)
        self.attach_device()
        self.wait_connected('2')
        self.assertNotEqual(self.connection.session_id, first_session)
        self.wait(lambda: outputs
                          and outputs[-1].session_id == self.connection.session_id
                          and not outputs[-1].chassis_valid
                          and not outputs[-1].gimbal_valid)
        self.assertEqual(self.values()['tx_frames'], '0')

    def test_big_yaw_placeholder_is_suppressed_when_feedback_is_unavailable(self):
        master = self.attach_device()
        self.start_node(('-p', 'big_yaw_feedback_available:=false'))
        self.wait_connected()
        master.write(gimbal_frame(12, angles=(0.0, -0.3, 0.2)))
        self.wait(lambda: len(self.joints) == 1)
        self.assertEqual(self.joints[0].name, ['small_yaw_joint', 'pitch_joint'])
        self.assertEqual(self.values()['big_yaw_feedback_available'], '0')
