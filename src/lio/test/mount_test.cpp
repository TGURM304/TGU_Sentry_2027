#include <gtest/gtest.h>
#include "ros/conversion.hpp"

using namespace zlio::ros;

TEST(Mount, IdentityAndInvalid) {
    nav_msgs::msg::Odometry imu;
    imu.child_frame_id = "imu";
    imu.pose.pose.position.z = 2;
    imu.twist.twist.angular.x = 1;
    imu.pose.covariance[5] = imu.pose.covariance[30] = .25;
    EXPECT_EQ(baseOdometry(imu, {}, "imu"), imu);
    EXPECT_THROW(mountingPose({0, 0}, {0, 0, 0, 1}), std::invalid_argument);
    EXPECT_THROW(mountingPose({0, 0, 0}, {0, 0, 0, 0}), std::invalid_argument);
}

TEST(Mount, RotationAboutBase) {
    // IMU 在基准前方 1 m，安装偏航 90 度，基准原地旋转
    const auto mount = mountingPose({1, 0, 0}, {0, 0, 1, 1});
    nav_msgs::msg::Odometry imu;
    imu.header.frame_id = "odom";
    imu.header.stamp.sec = 42;
    imu.child_frame_id = "imu";
    imu.pose.pose.position.y = 1;
    imu.pose.pose.orientation.w = 0;
    imu.pose.pose.orientation.z = 1;
    imu.twist.twist.linear.x = 2;
    imu.twist.twist.angular.z = 2;
    imu.pose.covariance[35] = .04;
    imu.twist.covariance[35] = .09;
    imu.twist.covariance[0] = .02;
    imu.twist.covariance[5] = imu.twist.covariance[30] = .01;
    const auto base = baseOdometry(imu, mount, "base_link");
    EXPECT_EQ(base.header, imu.header);
    EXPECT_EQ(base.child_frame_id, "base_link");
    EXPECT_NEAR(base.pose.pose.position.y, 0, 1e-12);
    EXPECT_NEAR(base.pose.pose.orientation.z, std::sqrt(.5), 1e-12);
    EXPECT_NEAR(base.twist.twist.linear.x, 0, 1e-12);
    EXPECT_NEAR(base.twist.twist.linear.y, 0, 1e-12);
    EXPECT_NEAR(base.twist.twist.angular.z, 2, 1e-12);
    EXPECT_NEAR(base.pose.covariance[0], .04, 1e-12);
    EXPECT_NEAR(base.pose.covariance[5], .04, 1e-12);
    EXPECT_NEAR(base.twist.covariance[7], .09, 1e-12);
    EXPECT_NEAR(base.twist.covariance[11], -.08, 1e-12);
    EXPECT_NEAR(base.twist.covariance[31], -.08, 1e-12);
}
