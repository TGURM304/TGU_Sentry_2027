#include "robot_state/imu_transform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace robot_state {
    namespace {
        std::array<double, 9> rotate_covariance(const std::array<double, 9> &input,
                                                const tf2::Matrix3x3 &rotation) {
            // -1 表示该物理量不可用，全零表示协方差未知
            if (input[0] == -1.0) return input;
            if (!std::all_of(input.begin(), input.end(), [](double value) { return std::isfinite(value); }))
                throw std::invalid_argument("IMU covariance contains nonfinite values");
            const tf2::Matrix3x3 covariance(input[0], input[1], input[2],
                                            input[3], input[4], input[5],
                                            input[6], input[7], input[8]);
            const auto transformed = rotation * covariance * rotation.transpose();
            std::array < double, 9 > output{};
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                    output[row * 3 + column] = transformed[row][column];
            if (!std::all_of(output.begin(), output.end(), [](double value) { return std::isfinite(value); }))
                throw std::invalid_argument("Rotated IMU covariance is nonfinite");
            return output;
        }

        void rotate_vector(geometry_msgs::msg::Vector3 &value, const tf2::Matrix3x3 &rotation) {
            const auto transformed = rotation * tf2::Vector3(value.x, value.y, value.z);
            if (!std::isfinite(transformed.x()) || !std::isfinite(transformed.y()) ||
                !std::isfinite(transformed.z()))
                throw std::invalid_argument("Rotated IMU vector is nonfinite");
            value.x = transformed.x();
            value.y = transformed.y();
            value.z = transformed.z();
        }
    }

    ImuTransform::ImuTransform(const std::vector<double> &rotation, std::string target_frame_id)
        : target_frame_id_(std::move(target_frame_id)) {
        if (target_frame_id_.empty() || rotation.size() != 9 ||
            !std::all_of(rotation.begin(), rotation.end(), [](double value) { return std::isfinite(value); }))
            throw std::invalid_argument("imu_rotation_matrix requires 9 finite values and a nonempty target frame");
        rotation_.setValue(rotation[0], rotation[1], rotation[2],
                           rotation[3], rotation[4], rotation[5],
                           rotation[6], rotation[7], rotation[8]);
        const auto identity = rotation_ * rotation_.transpose();
        constexpr double tolerance = 1e-6;
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
                if (!std::isfinite(identity[row][column]) ||
                    std::abs(identity[row][column] - (row == column ? 1.0 : 0.0)) > tolerance)
                    throw std::invalid_argument("imu_rotation_matrix must be orthonormal");
        if (std::abs(rotation_.determinant() - 1.0) > tolerance)
            throw std::invalid_argument("imu_rotation_matrix determinant must be +1");
        tf2::Quaternion input_to_target;
        rotation_.getRotation(input_to_target);
        target_to_input_ = input_to_target.normalized().inverse();
    }

    sensor_msgs::msg::Imu ImuTransform::apply(const sensor_msgs::msg::Imu &input) const {
        auto output = input;
        output.header.frame_id = target_frame_id_;
        if (input.angular_velocity_covariance[0] != -1.0)
            rotate_vector(output.angular_velocity, rotation_);
        if (input.linear_acceleration_covariance[0] != -1.0)
            rotate_vector(output.linear_acceleration, rotation_);
        if (input.orientation_covariance[0] != -1.0) {
            const auto &q = input.orientation;
            const double norm = std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z));
            if (!std::isfinite(norm) || norm <= 0.0)
                throw std::invalid_argument("IMU quaternion must have a finite positive norm");
            const tf2::Quaternion input_to_reference(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
            // R_reference_target = R_reference_input * transpose(R_target_input)
            const auto orientation = (input_to_reference * target_to_input_).normalized();
            output.orientation.w = orientation.w();
            output.orientation.x = orientation.x();
            output.orientation.y = orientation.y();
            output.orientation.z = orientation.z();
        }
        output.orientation_covariance = rotate_covariance(input.orientation_covariance, rotation_);
        output.angular_velocity_covariance = rotate_covariance(input.angular_velocity_covariance, rotation_);
        output.linear_acceleration_covariance = rotate_covariance(input.linear_acceleration_covariance, rotation_);
        return output;
    }
}
