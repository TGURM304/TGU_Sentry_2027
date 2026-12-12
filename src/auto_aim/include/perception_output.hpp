#pragma once

#include "tracker/tracker.hpp"

#include <interfaces/msg/tracked_target_array.hpp>
#include <interfaces/msg/armor_pose.hpp>
#include <std_msgs/msg/header.hpp>

namespace auto_aim {
    std::uint8_t armor_type_message(ArmorType type);

    // header 使用相机机体坐标系，有效帧时间来自主机收帧时刻
    // 失效空结果由调用方提供失效事件的 ROS 时间
    interfaces::msg::TrackedTargetArray
    make_perception_output(const TrackerResult &tracking, const std_msgs::msg::Header &header,
                           TrackerClock::time_point frame_received_at, bool imu_compensated);
} // namespace auto_aim
