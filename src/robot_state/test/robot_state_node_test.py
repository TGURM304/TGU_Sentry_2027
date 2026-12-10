"""通过实际 ROS 话题验证 IMU、诊断和数据恢复"""

import os
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState

EXECUTABLE = os.environ['ROBOT_STATE_TEST_EXECUTABLE']


class RobotStateNodeTest(unittest.TestCase):
    node_parameters = []

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('robot_state_node_test')
        self.addCleanup(self.node.destroy_node)
        self.imu_pub = self.node.create_publisher(Imu, '/host_comm/imu', qos_profile_sensor_data)
        self.host_pub = self.node.create_publisher(DiagnosticArray, '/host_comm/status', 5)
        self.joint_pub = self.node.create_publisher(JointState, '/host_comm/joint_states', qos_profile_sensor_data)
        self.output = []
        self.joints = []
        self.report = {}
        self.node.create_subscription(Imu, '/robot_state/imu', self.output.append, qos_profile_sensor_data)
        self.node.create_subscription(JointState, '/joint_states', self.joints.append, qos_profile_sensor_data)
        self.node.create_subscription(DiagnosticArray, '/robot_state/status', self.on_status, 5)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        self.process = subprocess.Popen([
            EXECUTABLE, '--ros-args',
            '-p', 'history_capacity:=2',
            '-p', 'history_retention_ms:=1000',
            '-p', 'imu_timeout_ms:=300',
            '-p', 'joint_timeout_ms:=300',
            '-p', 'comm_timeout_ms:=300',
            '-p', 'status_period_ms:=50',
            *self.node_parameters,
        ], stdout=self.log, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
        self.addCleanup(self.stop_process)
        self.wait(lambda: len(self.report) == 4 and
                          self.imu_pub.get_subscription_count() == 1 and
                          self.joint_pub.get_subscription_count() == 1 and
                          self.host_pub.get_subscription_count() == 1)

    def stop_process(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def on_status(self, message):
        self.report = {entry.name.rsplit('/', 1)[-1]: entry for entry in message.status}

    def values(self, name):
        return {item.key: item.value for item in self.report[name].values}

    def wait(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if condition():
                return
        self.log.seek(0)
        self.fail(f'Timed out, report={self.report}, log={self.log.read()}')

    def send_imu(self, invalid=False):
        message = Imu()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = 'imu_link'
        message.orientation.w = 1.0
        message.angular_velocity.x = float('nan') if invalid else 2.0
        message.linear_acceleration.z = 9.8
        self.imu_pub.publish(message)
        return message

    def test_invalid_timestamp_keeps_node_alive(self):
        for seconds, nanoseconds in [(-1, 0), (1, 1000000000)]:
            before = int(self.values('imu')['invalid'])
            message = Imu()
            message.header.frame_id = 'imu_link'
            message.header.stamp.sec = seconds
            message.header.stamp.nanosec = nanoseconds
            message.orientation.w = 1.0
            self.imu_pub.publish(message)
            self.wait(lambda: int(self.values('imu')['invalid']) > before)
            self.assertIsNone(self.process.poll())
        self.send_imu()
        self.wait(lambda: len(self.output) > 0)

    def send_host_status(self, connected):
        message = DiagnosticArray()
        entry = DiagnosticStatus()
        entry.name = '/host_comm/serial'
        entry.level = DiagnosticStatus.OK if connected else DiagnosticStatus.ERROR
        from diagnostic_msgs.msg import KeyValue
        entry.values = [KeyValue(key='connected', value='1' if connected else '0')]
        message.status = [entry]
        self.host_pub.publish(message)

    def test_health_invalid_recovery_timeout_and_bounded_history(self):
        self.assertEqual(self.report['imu'].level, DiagnosticStatus.WARN)
        self.assertEqual(self.report['localization'].level, DiagnosticStatus.WARN)
        self.assertEqual(self.report['communication'].level, DiagnosticStatus.WARN)
        self.send_host_status(False)
        self.wait(lambda: self.report['communication'].level == DiagnosticStatus.ERROR)
        self.send_host_status(True)
        self.wait(lambda: self.report['communication'].level == DiagnosticStatus.OK)
        self.send_imu()
        self.wait(lambda: len(self.output) == 1 and self.report['imu'].level == DiagnosticStatus.OK)
        self.assertEqual(self.values('imu')['stamp_source'], 'host_receive_time')
        self.send_imu(invalid=True)
        self.wait(lambda: self.report['imu'].level == DiagnosticStatus.ERROR and
                          self.values('imu')['invalid'] == '1')
        self.assertEqual(len(self.output), 1)
        self.send_imu()
        self.wait(lambda: len(self.output) == 2 and self.report['imu'].level == DiagnosticStatus.OK)
        self.send_imu()
        self.wait(lambda: len(self.output) == 3 and self.values('imu')['history_size'] == '2')
        self.assertEqual(self.report['localization'].level, DiagnosticStatus.WARN)
        self.assertEqual(self.node.count_publishers('/tf'), 0)
        self.assertEqual(self.node.count_publishers('/tf_static'), 0)
        self.wait(lambda: self.report['imu'].level == DiagnosticStatus.STALE and
                          self.report['communication'].level == DiagnosticStatus.STALE)
        self.assertEqual(self.values('imu')['timed_out'], '1')

    def test_joint_feedback_validation_timeout_and_imu_independence(self):
        self.assertEqual(self.report['joints'].level, DiagnosticStatus.WARN)
        self.send_imu()
        self.wait(lambda: len(self.output) == 1)
        message = JointState()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = ['chassis_joint', 'small_yaw_joint', 'pitch_joint']
        message.position = [0.4, -0.3, 0.2]
        self.joint_pub.publish(message)
        self.wait(lambda: len(self.joints) == 1 and self.report['joints'].level == DiagnosticStatus.OK)
        self.assertEqual(self.joints[0], message)
        self.assertEqual(len(self.joints[0].velocity), 0)

        # 重复时间戳和数组不匹配均不能覆盖最新有效关节状态
        self.joint_pub.publish(message)
        self.wait(lambda: self.values('joints')['invalid'] == '1')
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.position = [0.4]
        self.joint_pub.publish(message)
        self.wait(lambda: self.values('joints')['invalid'] == '2')
        self.assertEqual(len(self.joints), 1)
        self.send_imu()
        self.wait(lambda: len(self.output) == 2 and self.report['imu'].level == DiagnosticStatus.OK)
        self.wait(lambda: self.report['joints'].level == DiagnosticStatus.STALE)
        self.assertEqual(self.values('joints')['timed_out'], '1')
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.position = [0.5, 0.1, 0.0]
        self.joint_pub.publish(message)
        self.wait(lambda: len(self.joints) == 2 and self.report['joints'].level == DiagnosticStatus.OK)
        self.assertEqual(self.values('joints')['history_size'], '2')

    def test_partial_joint_feedback_preserves_other_joints_and_imu(self):
        message = JointState()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = ['small_yaw_joint', 'pitch_joint']
        message.position = [-0.3, 0.2]
        self.joint_pub.publish(message)
        self.wait(lambda: len(self.joints) == 1 and
                          self.values('joints').get('small_yaw_joint.available') == '1')
        self.assertEqual(self.joints[0].name, message.name)
        self.assertEqual(self.report['joints'].level, DiagnosticStatus.WARN)
        self.assertEqual(self.values('joints')['chassis_joint.available'], '0')
        self.assertEqual(self.values('joints')['chassis_joint.position_rad'], 'N/A')
        self.assertEqual(self.values('joints')['pitch_joint.available'], '1')
        self.send_imu()
        self.wait(lambda: len(self.output) == 1 and self.report['imu'].level == DiagnosticStatus.OK)

        message.header.stamp = self.node.get_clock().now().to_msg()
        message.name = ['chassis_joint']
        message.position = [0.4]
        self.joint_pub.publish(message)
        self.wait(lambda: len(self.joints) == 2 and
                          self.values('joints').get('chassis_joint.available') == '1')
        self.assertEqual(self.joints[1].name, ['chassis_joint'])
        self.assertEqual(self.values('joints')['small_yaw_joint.available'], '1')


class RotatedRobotStateNodeTest(RobotStateNodeTest):
    node_parameters = [
        '-p', 'imu_target_frame_id:=rotated_imu',
        '-p', 'imu_rotation_matrix:=[0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]',
    ]

    def test_rotated_output_through_node(self):
        source = self.send_imu()
        self.wait(lambda: len(self.output) == 1)
        output = self.output[0]
        self.assertEqual(output.header.frame_id, 'rotated_imu')
        self.assertEqual(output.header.stamp, source.header.stamp)
        self.assertAlmostEqual(output.angular_velocity.x, 0.0)
        self.assertAlmostEqual(output.angular_velocity.y, 2.0)
        self.assertAlmostEqual(output.orientation.w, 2.0 ** -0.5)
        self.assertAlmostEqual(output.orientation.z, -(2.0 ** -0.5))


if __name__ == '__main__':
    unittest.main()
