#pragma once

#include <string>
#include <vector>

#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

namespace host_comm {
    // R 将输入 IMU 坐标分量转换到目标坐标分量，矩阵按行排列
    class ImuTransform {
    public:
        ImuTransform(const std::vector<double> &rotation, std::string target_frame_id);

        sensor_msgs::msg::Imu apply(const sensor_msgs::msg::Imu &input) const;

        // 绕 Z 轴的安装航向偏置，用于将上位机前左上航向目标换算回下位机 INS 坐标系
        double yaw_offset_rad() const { return yaw_offset_rad_; }

    private:
        tf2::Matrix3x3 rotation_;
        tf2::Quaternion target_to_input_;
        double yaw_offset_rad_ = 0.0;
        std::string target_frame_id_;
    };
} // namespace host_comm
