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
} // namespace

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
    const tf2::Quaternion input_q(input.orientation.x, input.orientation.y, input.orientation.z,
                                  input.orientation.w);
    const tf2::Quaternion output_q(output.orientation.x, output.orientation.y, output.orientation.z,
                                   output.orientation.w);
    const auto reference_input = tf2::Matrix3x3(input_q) * tf2::Vector3(1.0, 2.0, 3.0);
    const auto reference_output = tf2::Matrix3x3(output_q) * tf2::Vector3(-2.0, 1.0, 3.0);
    EXPECT_NEAR((reference_input - reference_output).length(), 0.0, 1e-12);
}

TEST(ImuTransform, HalfTurnZAlignsBackwardRightImuPitchToFlu) {
    // 绕 Z 轴旋转 180 度，将 X 朝后 Y 朝右 Z 朝上的原始 IMU 对齐到前左上坐标系
    const std::vector<double> half_turn_z{-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0};
    const robot_state::ImuTransform transform(half_turn_z, "imu_link");
    constexpr double pitch_down_rad = 0.35;
    constexpr double gravity_mps2 = 9.81;

    // 低头时原始 IMU 绕自身 +Y 轴负向转动，X 轴抬高导致加速度 X 为正
    auto input = sample();
    tf2::Quaternion raw_orientation;
    raw_orientation.setRPY(0.0, -pitch_down_rad, 0.0);
    input.orientation.w = raw_orientation.w();
    input.orientation.x = raw_orientation.x();
    input.orientation.y = raw_orientation.y();
    input.orientation.z = raw_orientation.z();
    input.angular_velocity.x = 0.1;
    input.angular_velocity.y = -0.5;
    input.angular_velocity.z = 0.8;
    input.linear_acceleration.x = gravity_mps2 * std::sin(pitch_down_rad);
    input.linear_acceleration.y = 0.0;
    input.linear_acceleration.z = gravity_mps2 * std::cos(pitch_down_rad);

    const auto output = transform.apply(input);
    EXPECT_NEAR(output.angular_velocity.x, -0.1, 1e-12);
    EXPECT_NEAR(output.angular_velocity.y, 0.5, 1e-12);
    EXPECT_NEAR(output.angular_velocity.z, 0.8, 1e-12);
    EXPECT_NEAR(output.linear_acceleration.x, -gravity_mps2 * std::sin(pitch_down_rad), 1e-12);
    EXPECT_NEAR(output.linear_acceleration.y, 0.0, 1e-12);
    EXPECT_NEAR(output.linear_acceleration.z, gravity_mps2 * std::cos(pitch_down_rad), 1e-12);

    // 转换后在参考系中前向轴低头角为负，水平正前方目标高度保持为零
    const tf2::Quaternion output_q(output.orientation.x, output.orientation.y, output.orientation.z,
                                   output.orientation.w);
    const tf2::Matrix3x3 rotation_reference_imu(output_q);
    const auto forward_reference = rotation_reference_imu * tf2::Vector3(1.0, 0.0, 0.0);
    const double reference_pitch = std::atan2(
        forward_reference.z(), std::hypot(forward_reference.x(), forward_reference.y()));
    EXPECT_NEAR(reference_pitch, -pitch_down_rad, 1e-12);

    const tf2::Vector3 level_target_in_pitched_body(
        2.0 * std::cos(pitch_down_rad), 0.0, 2.0 * std::sin(pitch_down_rad));
    const auto target_reference = rotation_reference_imu * level_target_in_pitched_body;
    EXPECT_NEAR(target_reference.z(), 0.0, 1e-12);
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

TEST(ImuTransform, RejectsInvalidMatrix) {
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
}
