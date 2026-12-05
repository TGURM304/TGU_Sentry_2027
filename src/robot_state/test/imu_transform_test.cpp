#include "robot_state/imu_transform.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

namespace {
    const std::vector<double> identity{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    const std::vector<double> quarter_turn_z{0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};

    sensor_msgs::msg::Imu sample() {
        sensor_msgs::msg::Imu input;
        input.header.frame_id = "sensor_imu";
        input.header.stamp.sec = 42;
        input.orientation.w = 1.0;
        input.angular_velocity.x = 1.0;
        input.angular_velocity.y = 2.0;
        input.angular_velocity.z = 3.0;
        input.linear_acceleration = input.angular_velocity;
        input.orientation_covariance = {1.0, 0.2, 0.3, 0.2, 4.0, 0.4, 0.3, 0.4, 9.0};
        input.angular_velocity_covariance = input.orientation_covariance;
        input.linear_acceleration_covariance = input.orientation_covariance;
        return input;
    }
}

TEST(ImuTransform, IdentityPreservesDataAndStamp) {
    const robot_state::ImuTransform transform(identity, "target_imu");
    const auto input = sample();
    const auto output = transform.apply(input);
    EXPECT_EQ(output.header.stamp, input.header.stamp);
    EXPECT_EQ(output.header.frame_id, "target_imu");
    EXPECT_EQ(output.orientation, input.orientation);
    EXPECT_EQ(output.angular_velocity, input.angular_velocity);
    EXPECT_EQ(output.linear_acceleration, input.linear_acceleration);
    EXPECT_EQ(output.orientation_covariance, input.orientation_covariance);
    EXPECT_EQ(output.angular_velocity_covariance, input.angular_velocity_covariance);
    EXPECT_EQ(output.linear_acceleration_covariance, input.linear_acceleration_covariance);
}

TEST(ImuTransform, RotatesVectorsCovarianceAndRightMultipliesInverseMountRotation) {
    const robot_state::ImuTransform transform(quarter_turn_z, "target_imu");
    auto input = sample();
    // 输入绕 X 轴旋转 90 度，与安装 Z 轴旋转不交换
    input.orientation.w = std::sqrt(0.5);
    input.orientation.x = std::sqrt(0.5);
    const auto output = transform.apply(input);
    EXPECT_DOUBLE_EQ(output.angular_velocity.x, -2.0);
    EXPECT_DOUBLE_EQ(output.angular_velocity.y, 1.0);
    EXPECT_DOUBLE_EQ(output.angular_velocity.z, 3.0);
    EXPECT_EQ(output.angular_velocity, output.linear_acceleration);
    const std::array<double, 9> covariance{4.0, -0.2, -0.4, -0.2, 1.0, 0.3, -0.4, 0.3, 9.0};
    EXPECT_EQ(output.orientation_covariance, covariance);
    EXPECT_EQ(output.angular_velocity_covariance, covariance);
    EXPECT_EQ(output.linear_acceleration_covariance, covariance);
    EXPECT_NEAR(output.orientation.w, 0.5, 1e-12);
    EXPECT_NEAR(output.orientation.x, 0.5, 1e-12);
    EXPECT_NEAR(output.orientation.y, 0.5, 1e-12);
    EXPECT_NEAR(output.orientation.z, -0.5, 1e-12);
    // 输出姿态和向量组合仍表达相同的参考系物理向量
    const tf2::Quaternion input_q(input.orientation.x, input.orientation.y, input.orientation.z, input.orientation.w);
    const tf2::Quaternion output_q(output.orientation.x, output.orientation.y, output.orientation.z,
                                   output.orientation.w);
    const auto reference_input = tf2::Matrix3x3(input_q) * tf2::Vector3(1.0, 2.0, 3.0);
    const auto reference_output = tf2::Matrix3x3(output_q) * tf2::Vector3(-2.0, 1.0, 3.0);
    EXPECT_NEAR((reference_input - reference_output).length(), 0.0, 1e-12);
}

TEST(ImuTransform, PreservesUnavailableOrientationAndUnknownCovariance) {
    const robot_state::ImuTransform transform(quarter_turn_z, "target_imu");
    auto input = sample();
    input.orientation_covariance[0] = -1.0;
    input.orientation.w = std::numeric_limits<double>::quiet_NaN();
    input.angular_velocity_covariance.fill(0.0);
    const auto output = transform.apply(input);
    EXPECT_EQ(output.orientation_covariance, input.orientation_covariance);
    EXPECT_TRUE(std::isnan(output.orientation.w));
    EXPECT_EQ(output.angular_velocity_covariance, input.angular_velocity_covariance);
    EXPECT_DOUBLE_EQ(output.angular_velocity.x, -2.0);
}

TEST(ImuTransform, RejectsInvalidMatrixAndQuaternion) {
    EXPECT_THROW(robot_state::ImuTransform({1.0, 0.0}, "target"), std::invalid_argument);
    EXPECT_THROW(robot_state::ImuTransform(identity, ""), std::invalid_argument);
    auto invalid = identity;
    invalid[0] = 2.0;
    EXPECT_THROW(robot_state::ImuTransform(invalid, "target"), std::invalid_argument);
    invalid = identity;
    invalid[0] = -1.0;
    EXPECT_THROW(robot_state::ImuTransform(invalid, "target"), std::invalid_argument);
    invalid[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(robot_state::ImuTransform(invalid, "target"), std::invalid_argument);
    const robot_state::ImuTransform transform(identity, "target");
    auto input = sample();
    input.orientation.w = 0.0;
    EXPECT_THROW(transform.apply(input), std::invalid_argument);
    input.orientation.w = 2.0;
    EXPECT_DOUBLE_EQ(transform.apply(input).orientation.w, 1.0);
}
