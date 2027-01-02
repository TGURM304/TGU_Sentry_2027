"""使用独立编码器和伪终端验证 ROS 节点入口"""

import binascii
import math
import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import tempfile
import time
import threading
import unittest

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from interfaces.msg import ConnectionState, GimbalAngleRequest, MotionRequest
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState

EXECUTABLE = os.environ['HOST_COMM_TEST_EXECUTABLE']


def imu_frame(timestamp, *, accel_x=1.0, invalid=False, orientation=(1.0, 0.0, 0.0, 0.0)):
    accel = (float('nan') if invalid else accel_x, 2.0, 3.0)
    gyro = (4.0, 5.0, 6.0)
    payload = struct.pack('<I10f', timestamp, *accel, *gyro, *orientation)
    data = struct.pack('<HH', 0x101, len(payload)) + payload
    return b'\xa5\x5a' + data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))


def gimbal_frame(timestamp, angles=(0.4, -0.3, 0.2), velocities=(1.5, -2.0, 0.75),
                 torques=(-0.5, 0.25, 1.25)):
    payload = struct.pack('<I9f', timestamp, *angles, *velocities, *torques)
    assert len(payload) == 40
    data = struct.pack('<HH', 0x102, len(payload)) + payload
    return b'\xa5\x5a' + data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))


def read_tx_frames(master, count, timeout=2.0):
    fd = master.fileno()
    buf = bytearray()
    frames = []
    deadline = time.monotonic() + timeout
    while len(frames) < count and time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        ready, _, _ = select.select([fd], [], [], min(0.05, remaining))
        if ready:
            chunk = os.read(fd, 4096)
            if not chunk:
                break
            buf.extend(chunk)
        while len(buf) >= 8:
            if buf[0] != 0xa5 or buf[1] != 0x5a:
                del buf[0]
                continue
            packet_id, length = struct.unpack_from('<HH', buf, 2)
            total = 8 + length
            if len(buf) < total:
                break
            body = bytes(buf[2:6 + length])
            crc, = struct.unpack_from('<H', buf, 6 + length)
            assert crc == binascii.crc_hqx(body, 0xffff), f'Bad CRC for 0x{packet_id:03x}'
            frames.append((packet_id, bytes(buf[6:6 + length])))
            del buf[:total]
    return frames


class HostCommNodeTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.device = Path(self.directory.name) / 'serial'
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('host_comm_node_test')
        self.addCleanup(self.node.destroy_node)
        telemetry = QoSProfile(depth=256, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.samples = []
        self.joints = []
        self.report = None
        self.connection = None
        self.node.create_subscription(
            Imu, '/host_comm/imu', self.samples.append, telemetry)
        self.node.create_subscription(
            JointState, '/joint_states', self.joints.append, telemetry)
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

    def test_imu_mount_rotation(self):
        master = self.attach_device()
        self.start_node(['-p', 'imu_rotation_matrix:=[-1.0,0.0,0.0,0.0,-1.0,0.0,0.0,0.0,1.0]'])
        self.wait_connected()
        master.write(imu_frame(42))
        self.wait(lambda: len(self.samples) == 1)
        sample = self.samples[0]
        self.assertEqual(sample.header.frame_id, 'test_imu')
        self.assertEqual(sample.linear_acceleration.x, -1.0)
        self.assertEqual(sample.angular_velocity.y, -5.0)
        self.assertEqual(sample.angular_velocity.z, 6.0)
        self.assertAlmostEqual(abs(sample.orientation.z), 1.0)
        self.assertAlmostEqual(sample.orientation.w, 0.0)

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
        self.start_node()
        self.wait_connected()
        # 拒收历史版本的载荷，避免按新布局误读
        for count, size in enumerate((16, 36), 1):
            old_data = struct.pack('<HH', 0x102, size) + bytes(size)
            master.write(b'\xa5\x5a' + old_data + struct.pack('<H', binascii.crc_hqx(old_data, 0xffff)))
            self.wait(lambda: self.values()['bad_length'] == str(count))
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
        self.assertEqual(len(self.joints[0].position), 3)
        self.assertEqual(list(self.joints[0].velocity), [1.5, -2.0, 0.75])
        self.assertEqual(list(self.joints[0].effort), [-0.5, 0.25, 1.25])
        self.assertGreater(self.joints[0].header.stamp.sec, 0)
        master.write(gimbal_frame(101, angles=(0.0, float('nan'), 0.0)))
        self.wait(lambda: len(self.joints) == 2 and self.values()['invalid_joint_values'] == '1')
        self.assertEqual(self.joints[1].name, ['chassis_joint', 'pitch_joint'])
        self.assertEqual(list(self.joints[1].position), [0.0, 0.0])
        self.assertEqual(list(self.joints[1].velocity), [1.5, 0.75])
        self.assertEqual(list(self.joints[1].effort), [-0.5, 1.25])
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

    def test_chassis_and_gimbal_requests_are_encoded_and_sent(self):
        master = self.attach_device()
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
        request.gimbal_expires_at = request.chassis_expires_at
        request.gimbal_mode = GimbalAngleRequest.MODE_TRACK
        request.big_yaw_valid = True
        request.small_yaw_valid = True
        request.pitch_valid = True
        request.big_yaw_target_rad = 0.4
        request.big_yaw_vel_ff_radps = 0.25
        request.small_yaw_target_rad = 0.6
        request.small_yaw_vel_ff_radps = -0.2
        request.pitch_target_rad = -0.15
        request.pitch_vel_ff_radps = 0.1
        request.fire_permitted = True
        request.fire_expires_at = (current_time + Duration(seconds=0.1)).to_msg()
        publisher.publish(request)
        self.wait(lambda: self.values().get('prepared_chassis') == '1'
                          and self.values().get('prepared_gimbal') == '1'
                          and self.values().get('tx_frames') == '2')
        self.assertEqual(self.values()['motion_tx_enabled'], '1')
        frames = read_tx_frames(master, 2)
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0][0], 0x202)
        seq, valid_ms, vx, vy, wz = struct.unpack('<IH3f', frames[0][1])
        self.assertEqual(seq, 1)
        self.assertGreater(valid_ms, 0)
        self.assertAlmostEqual(vx, 1.0, places=5)
        self.assertAlmostEqual(vy, 0.0, places=5)
        self.assertAlmostEqual(wz, 0.0, places=5)

        self.assertEqual(frames[1][0], 0x201)
        gseq, gvalid_ms, flags, by, by_v, sy, sy_v, pt, pt_v = struct.unpack(
            '<IHB6f', frames[1][1])
        self.assertEqual(gseq, 1)
        self.assertGreater(gvalid_ms, 0)
        self.assertLessEqual(gvalid_ms, 100)
        self.assertEqual(flags, 0x0f)
        self.assertAlmostEqual(by, 0.4, places=5)
        self.assertAlmostEqual(by_v, 0.25, places=5)
        self.assertAlmostEqual(sy, 0.6, places=5)
        self.assertAlmostEqual(sy_v, -0.2, places=5)
        self.assertAlmostEqual(pt, -0.15, places=5)
        self.assertAlmostEqual(pt_v, 0.1, places=5)

        request.session_id += 1
        publisher.publish(request)
        self.wait(lambda: self.values().get('rejected_motion') == '2')
        self.assertEqual(self.values()['prepared_chassis'], '1')
        self.assertEqual(self.values()['prepared_gimbal'], '1')
        self.assertEqual(self.values()['tx_frames'], '2')

        current_time = self.node.get_clock().now()
        request.header.stamp = current_time.to_msg()
        request.session_id = self.connection.session_id
        request.chassis_valid = False
        request.gimbal_expires_at = (current_time + Duration(seconds=0.2)).to_msg()
        request.big_yaw_valid = False
        request.small_yaw_valid = True
        request.pitch_valid = False
        request.small_yaw_target_rad = float('nan')
        request.fire_permitted = False
        # 底盘从有效转为失效时发送一次零速清除包，同时非法的云台请求被拒绝
        publisher.publish(request)
        self.wait(lambda: self.values().get('rejected_motion') == '3'
                          and self.values().get('tx_frames') == '3')
        self.assertEqual(self.values()['prepared_gimbal'], '1')
        frames = read_tx_frames(master, 1)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][0], 0x202)
        chassis_cancel = struct.unpack('<IH3f', frames[0][1])
        self.assertEqual(chassis_cancel, (2, 0, 0.0, 0.0, 0.0))

        # 后续底盘保持失效时不重复发送底盘清除包
        request.small_yaw_target_rad = 0.3
        request.small_yaw_vel_ff_radps = 0.05
        publisher.publish(request)
        self.wait(lambda: self.values().get('prepared_gimbal') == '2'
                          and self.values().get('tx_frames') == '4')
        frames = read_tx_frames(master, 1)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][0], 0x201)
        gseq, _, flags, by, by_v, sy, sy_v, pt, pt_v = struct.unpack('<IHB6f', frames[0][1])
        self.assertEqual(gseq, 2)
        self.assertEqual(flags, 0x02)
        self.assertAlmostEqual(by, 0.0, places=5)
        self.assertAlmostEqual(by_v, 0.0, places=5)
        self.assertAlmostEqual(sy, 0.3, places=5)
        self.assertAlmostEqual(sy_v, 0.05, places=5)
        self.assertAlmostEqual(pt, 0.0, places=5)
        self.assertAlmostEqual(pt_v, 0.0, places=5)

        # 失效状态编码为一次清除包 后续空闲状态不重复发送
        request.big_yaw_valid = False
        request.small_yaw_valid = False
        request.pitch_valid = False
        publisher.publish(request)
        self.wait(lambda: self.values().get('tx_frames') == '5')
        frames = read_tx_frames(master, 1)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][0], 0x201)
        cancel = struct.unpack('<IHB6f', frames[0][1])
        self.assertEqual(cancel, (3, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        publisher.publish(request)
        self.spin_for(0.05)
        self.assertEqual(self.values()['tx_frames'], '5')

    def test_gimbal_yaw_target_applies_imu_rotation_yaw_offset(self):
        master = self.attach_device()
        self.start_node(extra_parameters=(
            '-p', 'imu_rotation_matrix:=[-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0]',
        ))
        self.wait_connected()
        publisher = self.node.create_publisher(
            MotionRequest, '/motion_control/request', qos_profile_sensor_data)
        self.wait(lambda: publisher.get_subscription_count() == 1)

        request = MotionRequest()
        current_time = self.node.get_clock().now()
        request.header.stamp = current_time.to_msg()
        request.header.frame_id = 'base_link'
        request.session_id = self.connection.session_id
        request.gimbal_expires_at = (current_time + Duration(seconds=0.2)).to_msg()
        request.big_yaw_valid = True
        request.small_yaw_valid = True
        request.pitch_valid = True
        request.big_yaw_target_rad = 0.2
        request.big_yaw_vel_ff_radps = 0.5
        request.small_yaw_target_rad = 0.3
        request.small_yaw_vel_ff_radps = -0.4
        request.pitch_target_rad = -0.1
        request.pitch_vel_ff_radps = 0.2
        publisher.publish(request)
        self.wait(lambda: self.values().get('tx_frames') == '1')
        frames = read_tx_frames(master, 1)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][0], 0x201)
        _, _, flags, by, by_v, sy, sy_v, pt, pt_v = struct.unpack('<IHB6f', frames[0][1])
        self.assertEqual(flags, 0x07)
        self.assertAlmostEqual(by, 0.2 + math.pi, places=5)
        self.assertAlmostEqual(by_v, 0.5, places=5)
        self.assertAlmostEqual(sy, 0.3 + math.pi, places=5)
        self.assertAlmostEqual(sy_v, -0.4, places=5)
        self.assertAlmostEqual(pt, -0.1, places=5)
        self.assertAlmostEqual(pt_v, 0.2, places=5)

    def test_manual_requests_pass_motion_control_and_send_over_serial(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        first_session = self.connection.session_id

        executable = Path(get_package_prefix('motion_control')) / (
            'lib/motion_control/motion_control_node')
        log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(log.close)
        motion = subprocess.Popen(
            [str(executable), '--ros-args', '-p', 'status_period_ms:=50',
             '-p', 'imu_timeout_ms:=2000', '-p', 'joint_timeout_ms:=2000'],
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

        # 注入 IMU 与关节状态反馈 满足双 yaw 协同器的实时闭环前提
        master.write(imu_frame(10, orientation=(1.0, 0.0, 0.0, 0.0)) +
                     gimbal_frame(10, angles=(0.0, 0.0, 0.0)))
        self.wait(lambda: len(self.samples) >= 1 and len(self.joints) >= 1)

        chassis = TwistStamped()
        chassis.header.stamp = self.node.get_clock().now().to_msg()
        chassis.header.frame_id = 'base_link'
        chassis.twist.linear.x = 0.4
        chassis.twist.angular.z = 0.2
        chassis_publisher.publish(chassis)
        self.wait(lambda: any(output.session_id == first_session
                              and output.chassis_valid
                              and not (output.big_yaw_valid or output.small_yaw_valid
                                       or output.pitch_valid)
                              and abs(output.chassis_velocity.linear.x - 0.4) < 1e-6
                              for output in outputs)
                          and self.report is not None
                          and int(self.values()['prepared_chassis']) > 0)

        gimbal = GimbalAngleRequest()
        gimbal.header.stamp = self.node.get_clock().now().to_msg()
        gimbal.header.frame_id = 'imu_reference'
        gimbal.mode = GimbalAngleRequest.MODE_TRACK
        gimbal.yaw_valid = True
        gimbal.pitch_valid = True
        gimbal.yaw_delta_rad = 0.1
        gimbal.pitch_delta_rad = -0.05
        gimbal.reference_attitude_valid = True
        gimbal.reference_yaw_rad = 0.25
        gimbal.reference_pitch_rad = 0.05
        gimbal.fire_permitted = True
        gimbal.fire_expires_at = (
            rclpy.time.Time.from_msg(gimbal.header.stamp) + Duration(seconds=0.2)).to_msg()
        gimbal_publisher.publish(gimbal)
        self.wait(lambda: any(output.session_id == first_session
                              and output.gimbal_mode == GimbalAngleRequest.MODE_TRACK
                              and output.big_yaw_valid
                              and output.small_yaw_valid
                              and output.pitch_valid
                              and abs(output.small_yaw_target_rad - 0.35) < 1e-5
                              and abs(output.pitch_target_rad - 0.0) < 1e-5
                              and output.fire_permitted
                              for output in outputs)
                          and int(self.values()['prepared_gimbal']) > 0)
        self.assertEqual(self.values()['motion_tx_enabled'], '1')
        self.assertGreater(int(self.values()['tx_frames']), 0)
        tx_frames = read_tx_frames(master, 2)
        gimbal_packets = [payload for pid, payload in tx_frames
                          if pid == 0x201 and struct.unpack('<IHB6f', payload)[1] > 0]
        if not gimbal_packets:
            more_frames = read_tx_frames(master, 20, timeout=0.5)
            gimbal_packets = [payload for pid, payload in more_frames
                              if pid == 0x201 and struct.unpack('<IHB6f', payload)[1] > 0]
        self.assertTrue(gimbal_packets)
        _, _, flags, by, _, sy, _, pt, _ = struct.unpack('<IHB6f', gimbal_packets[-1])
        self.assertEqual(flags, 0x0f)
        self.assertAlmostEqual(sy, 0.35, places=4)
        self.assertAlmostEqual(pt, 0.0, places=4)
        self.assertGreaterEqual(by, 0.0)

        self.wait(lambda: outputs
                          and outputs[-1].session_id == first_session
                          and not outputs[-1].chassis_valid
                          and not (outputs[-1].big_yaw_valid or outputs[-1].small_yaw_valid
                                   or outputs[-1].pitch_valid))
        master.close()
        self.wait(lambda: self.connection is not None
                          and not self.connection.connected
                          and outputs and outputs[-1].session_id == 0
                          and not outputs[-1].chassis_valid
                          and not (outputs[-1].big_yaw_valid or outputs[-1].small_yaw_valid
                                   or outputs[-1].pitch_valid))
        self.attach_device()
        self.wait_connected('2')
        self.assertNotEqual(self.connection.session_id, first_session)
        self.wait(lambda: outputs
                          and outputs[-1].session_id == self.connection.session_id
                          and not outputs[-1].chassis_valid
                          and not (outputs[-1].big_yaw_valid or outputs[-1].small_yaw_valid
                                   or outputs[-1].pitch_valid))

    def test_empty_gimbal_request_cancels_fire_through_motion_control(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        executable = Path(get_package_prefix('motion_control')) / (
            'lib/motion_control/motion_control_node')
        motion = subprocess.Popen(
            [str(executable), '--ros-args', '-p', 'request_timeout_ms:=1000',
             '-p', 'imu_timeout_ms:=2000', '-p', 'joint_timeout_ms:=2000'],
            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
        self.addCleanup(self.stop_node, motion)
        outputs = []
        self.node.create_subscription(
            MotionRequest, '/motion_control/request', outputs.append, qos_profile_sensor_data)
        publisher = self.node.create_publisher(
            GimbalAngleRequest, '/motion_control/gimbal_delta', qos_profile_sensor_data)
        self.wait(lambda: publisher.get_subscription_count() == 1 and outputs
                          and outputs[-1].session_id == self.connection.session_id)

        master.write(imu_frame(10, orientation=(1.0, 0.0, 0.0, 0.0)) +
                     gimbal_frame(10, angles=(0.0, 0.0, 0.0)))
        self.wait(lambda: len(self.samples) >= 1 and len(self.joints) >= 1)

        request = GimbalAngleRequest()
        request.header.stamp = self.node.get_clock().now().to_msg()
        request.header.frame_id = 'base_link'
        request.mode = GimbalAngleRequest.MODE_TRACK
        request.yaw_valid = request.pitch_valid = True
        request.reference_attitude_valid = True
        request.fire_permitted = True
        publisher.publish(request)
        self.spin_for(0.05)
        self.assertFalse(any(output.big_yaw_valid or output.small_yaw_valid or output.pitch_valid
                             for output in outputs))
        self.assertEqual(self.values()['tx_frames'], '0')

        request.header.stamp = self.node.get_clock().now().to_msg()
        request.header.frame_id = 'imu_reference'
        request.fire_expires_at = (
            rclpy.time.Time.from_msg(request.header.stamp) + Duration(seconds=1)).to_msg()
        publisher.publish(request)
        self.wait(lambda: outputs[-1].fire_permitted
                          and int(self.values()['prepared_gimbal']) > 0)
        cancel = GimbalAngleRequest()
        cancel.header.stamp = self.node.get_clock().now().to_msg()
        cancel.header.frame_id = 'imu_reference'
        cancel.mode = GimbalAngleRequest.MODE_HOLD
        publisher.publish(cancel)
        self.wait(lambda: not (outputs[-1].big_yaw_valid or outputs[-1].small_yaw_valid
                               or outputs[-1].pitch_valid)
                          and not outputs[-1].fire_permitted)
        frames = read_tx_frames(master, 100, timeout=0.08)
        packets = [struct.unpack('<IHB6f', payload) for pid, payload in frames if pid == 0x201]
        self.assertTrue(any(packet[2] & 0x08 for packet in packets))
        self.assertEqual(sum(packet[1] == 0 for packet in packets), 1)
        self.assertEqual(packets[-1][1:], (0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertLess(
            self.node.get_clock().now().nanoseconds -
            (request.header.stamp.sec * 1_000_000_000 + request.header.stamp.nanosec),
            1_000_000_000)
        publisher.publish(request)
        self.spin_for(0.05)
        self.assertFalse(outputs[-1].big_yaw_valid or outputs[-1].small_yaw_valid
                         or outputs[-1].pitch_valid)
        self.assertEqual(read_tx_frames(master, 1, timeout=0.05), [])

    def test_fire_deadline_expires_without_cancelling_gimbal(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        executable = Path(get_package_prefix('motion_control')) / (
            'lib/motion_control/motion_control_node')
        motion = subprocess.Popen(
            [str(executable), '--ros-args', '-p', 'request_timeout_ms:=200',
             '-p', 'imu_timeout_ms:=2000', '-p', 'joint_timeout_ms:=2000'],
            stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
        self.addCleanup(self.stop_node, motion)
        outputs = []
        self.node.create_subscription(
            MotionRequest, '/motion_control/request', outputs.append, qos_profile_sensor_data)
        publisher = self.node.create_publisher(
            GimbalAngleRequest, '/motion_control/gimbal_delta', qos_profile_sensor_data)
        self.wait(lambda: publisher.get_subscription_count() == 1 and outputs
                          and outputs[-1].session_id == self.connection.session_id)

        master.write(imu_frame(10, orientation=(1.0, 0.0, 0.0, 0.0)) +
                     gimbal_frame(10, angles=(0.0, 0.0, 0.0)))
        self.wait(lambda: len(self.samples) >= 1 and len(self.joints) >= 1)

        request = GimbalAngleRequest()
        sampled_at = self.node.get_clock().now()
        request.header.stamp = sampled_at.to_msg()
        request.header.frame_id = 'imu_reference'
        request.mode = GimbalAngleRequest.MODE_TRACK
        request.yaw_valid = request.pitch_valid = True
        request.yaw_delta_rad = 0.1
        request.fire_permitted = True
        deadline = sampled_at + Duration(seconds=0.1)
        request.fire_expires_at = deadline.to_msg()
        publisher.publish(request)
        self.wait(lambda: any(output.fire_permitted for output in outputs))
        self.wait(lambda: any(
            rclpy.time.Time.from_msg(output.header.stamp) >= deadline
            and output.small_yaw_valid and output.pitch_valid
            and not output.fire_permitted for output in outputs))
        for output in outputs:
            if output.small_yaw_valid:
                self.assertEqual(output.fire_expires_at, request.fire_expires_at)
                if rclpy.time.Time.from_msg(output.header.stamp) >= deadline:
                    self.assertFalse(output.fire_permitted)

        packets = [struct.unpack('<IHB6f', payload)
                   for pid, payload in read_tx_frames(master, 100, timeout=0.15)
                   if pid == 0x201]
        firing = [packet for packet in packets if packet[2] & 0x08]
        self.assertTrue(firing)
        self.assertTrue(all(0 < packet[1] <= 100 for packet in firing))
        aiming = [packet for packet in packets
                  if packet[1] > 0 and (packet[2] & 0x07) == 0x07 and not (packet[2] & 0x08)]
        self.assertTrue(aiming)
        self.assertAlmostEqual(aiming[-1][5], 0.1, places=4)

        # 直接进入串口节点的过期或未设置许可也必须清除
        self.stop_node(motion)
        direct = self.node.create_publisher(
            MotionRequest, '/motion_control/request', qos_profile_sensor_data)
        self.wait(lambda: direct.get_subscription_count() == 2)
        for expiry in (request.fire_expires_at, GimbalAngleRequest().fire_expires_at):
            command = MotionRequest()
            command.session_id = self.connection.session_id
            command.header.stamp = self.node.get_clock().now().to_msg()
            command.header.frame_id = 'base_link'
            command.gimbal_expires_at = (
                self.node.get_clock().now() + Duration(seconds=0.2)).to_msg()
            command.big_yaw_valid = True
            command.small_yaw_valid = True
            command.pitch_valid = True
            command.small_yaw_target_rad = 0.1
            command.fire_permitted = True
            command.fire_expires_at = expiry
            direct.publish(command)
            frames = read_tx_frames(master, 1)
            self.assertTrue(frames)
            packet = struct.unpack('<IHB6f', frames[0][1])
            self.assertGreater(packet[1], 0)
            self.assertEqual(packet[2] & 0x0f, 0x07)

    def test_invalid_velocity_and_effort_preserve_joint_alignment(self):
        master = self.attach_device()
        self.start_node()
        self.wait_connected()
        master.write(gimbal_frame(12, velocities=(float('inf'), 2.0, 3.0),
                                  torques=(1.0, -0.5, float('nan'))))
        self.wait(lambda: len(self.joints) == 1)
        self.assertEqual(self.joints[0].name, ['small_yaw_joint'])
        self.assertAlmostEqual(self.joints[0].position[0], -0.3)
        self.assertEqual(list(self.joints[0].velocity), [2.0])
        self.assertEqual(list(self.joints[0].effort), [-0.5])
        master.write(gimbal_frame(17, torques=(float('nan'),) * 3))
        self.wait(lambda: self.values()['invalid_joint_states'] == '1')
        self.assertEqual(len(self.joints), 1)
        master.write(gimbal_frame(22, angles=(7.5, 0.0, 0.0)))
        self.wait(lambda: len(self.joints) == 2)
        self.assertEqual(list(self.joints[1].position), [7.5, 0.0, 0.0])

    def test_dual_stream_1khz(self):
        master = self.attach_device()
        self.start_node(('-p', 'poll_period_ms:=1'))
        self.wait_connected()
        self.wait(lambda: self.node.count_publishers('/joint_states') == 1)
        self.spin_for(0.1)
        count = 2000
        # 将序号写入两个可观测字段，逐帧检查覆盖、重复和乱序
        frames = [imu_frame(i, accel_x=float(i)) + gimbal_frame(i, angles=(float(i), 0., 0.))
                  for i in range(1, count + 1)]

        def transmit():
            start = time.monotonic()
            for i, frame in enumerate(frames):
                time.sleep(max(0., start + i * 0.001 - time.monotonic()))
                master.write(frame)

        sender = threading.Thread(target=transmit)
        sender.start()
        while sender.is_alive():
            rclpy.spin_once(self.node, timeout_sec=0.01)
        sender.join()
        self.wait(lambda: int(self.values()['received']) >= 2 * count)
        self.spin_for(0.2)
        stats = self.values()
        print('双路测试', stats['received'], stats['published_imu'], stats['published_joint_states'],
              stats['overwritten'], len(self.samples), len(self.joints))
        self.assertEqual(int(stats['rx_bytes']), count * 100)
        self.assertEqual(int(stats['received']), 2 * count)
        self.assertEqual(int(stats['published_imu']), count)
        self.assertEqual(int(stats['published_joint_states']), count)
        for key in ('overwritten', 'bad_crc', 'bad_length', 'invalid_imu', 'invalid_joint_states'):
            self.assertEqual(stats[key], '0', key)
        expected = list(range(1, count + 1))
        self.assertEqual([m.linear_acceleration.x for m in self.samples], expected)
        self.assertEqual([m.position[0] for m in self.joints], expected)
