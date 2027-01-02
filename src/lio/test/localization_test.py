"""通过实际 ROS 话题验证定位有效性与数据恢复"""

import os
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from geometry_msgs.msg import PoseStamped
from interfaces.msg import LioStatus
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from std_msgs.msg import Bool

EXECUTABLE = os.environ['LOCALIZATION_TEST_EXECUTABLE']


class LocalizationTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('localization_test')
        self.addCleanup(self.node.destroy_node)
        self.log = tempfile.TemporaryFile(mode='w+')
        self.addCleanup(self.log.close)
        self.process = subprocess.Popen(
            [EXECUTABLE], stdout=self.log, stderr=subprocess.STDOUT,
            env=dict(os.environ, ROS_LOG_DIR=self.directory.name))
        self.addCleanup(self.stop_process)

    def stop_process(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(3)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()

    def wait(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if condition():
                return
        self.log.seek(0)
        self.fail(f'Timed out, log={self.log.read()}')

    def test_localization_gates(self):
        flag = self.node.create_publisher(Bool, '/lio/valid', 1)
        status = self.node.create_publisher(LioStatus, '/lio/status', 1)
        odom = self.node.create_publisher(Odometry, '/lio/base_odometry', 5)
        pose = self.node.create_publisher(PoseStamped, '/lio/base_pose', 5)
        states, poses, odoms, valid = [], [], [], []
        self.node.create_subscription(LioStatus, '/lio/localization/status', states.append, 1)
        self.node.create_subscription(Bool, '/lio/localization/valid', valid.append, 1)
        self.node.create_subscription(PoseStamped, '/lio/localization/pose', poses.append, 5)
        self.node.create_subscription(Odometry, '/lio/localization/odometry', odoms.append, 5)
        self.wait(lambda: states and valid and all(
            pub.get_subscription_count() for pub in (flag, status, odom, pose)))
        self.assertFalse(valid[-1].data)
        for count in (1, 2):
            flag.publish(Bool(data=True))
            s = LioStatus(state=LioStatus.MAPPING, odometry_valid=True, global_valid=True,
                          keyframe_count=count)
            s.header.frame_id = 'map'
            s.header.stamp = self.node.get_clock().now().to_msg()
            status.publish(s)
            self.wait(lambda: states[-1].keyframe_count == count)
            o = Odometry(child_frame_id='base_link')
            o.header.frame_id = 'odom'
            if count == 2:
                for offset, reason in [(0.15, '时间戳超前'), (-0.65, '到达时已过期')]:
                    o.header.stamp = (self.node.get_clock().now() + Duration(seconds=offset)).to_msg()
                    odom.publish(o)
                    self.wait(lambda: reason in states[-1].reason)
                    self.assertEqual(len(odoms), 1)
                    self.assertFalse(states[-1].odometry_valid)
            # 允许轻微超前，原样转发时间戳，拒收的未来帧不能污染历史
            lead = Duration(seconds=0.018 if count == 2 else 0.0)
            o.header.stamp = (self.node.get_clock().now() + lead).to_msg()
            o.twist.twist.linear.x = 1.25
            odom.publish(o)
            self.wait(lambda: len(odoms) == count)
            self.assertEqual(odoms[-1], o)
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp = o.header.stamp
            pose.publish(p)
            self.wait(lambda: len(poses) == count and valid[-1].data)
            self.assertEqual(poses[-1], p)
            if count == 1:
                s.header.stamp = self.node.get_clock().now().to_msg()
                s.global_valid = False
                s.state = LioStatus.DEGRADED
                status.publish(s)
                self.wait(lambda: not valid[-1].data and states[-1].odometry_valid)
                flag.publish(Bool(data=False))
                self.wait(lambda: not states[-1].odometry_valid)
        self.wait(lambda: not valid[-1].data and not states[-1].odometry_valid)
