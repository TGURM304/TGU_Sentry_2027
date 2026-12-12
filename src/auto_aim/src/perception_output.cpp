#include "perception_output.hpp"

#include <chrono>
#include <cstdint>

#include <interfaces/msg/armor_pose.hpp>

namespace auto_aim {
    std::uint8_t armor_type_message(ArmorType type) {
        switch (type) {
            case ArmorType::small:
                return interfaces::msg::ArmorPose::TYPE_SMALL;
            case ArmorType::big:
                return interfaces::msg::ArmorPose::TYPE_BIG;
            default:
                return interfaces::msg::ArmorPose::TYPE_UNKNOWN;
        }
    }

    interfaces::msg::TrackedTargetArray
    make_perception_output(const TrackerResult &tracking, const std_msgs::msg::Header &header,
                           TrackerClock::time_point frame_received_at, bool imu_compensated) {
        interfaces::msg::TrackedTargetArray output;
        output.header = header;
        output.imu_compensated = imu_compensated;
        output.targets.reserve(tracking.targets.size());

        bool selected_present = false;
        for (const auto &target: tracking.targets) {
            auto &item = output.targets.emplace_back();
            item.track_id = target.track_id;
            item.state = static_cast<std::uint8_t>(target.state);
            item.observed = target.observed;
            item.observation_age_ms =
                    static_cast<float>(std::chrono::duration<double, std::milli>(
                            frame_received_at - target.last_observed_at)
                        .count());
            item.label = target.last_armor.detection.label;
            item.color = target.last_armor.detection.color;
            item.armor_type = armor_type_message(target.last_armor.detection.type);
            item.position.x = target.filtered_position_camera_m[0];
            item.position.y = target.filtered_position_camera_m[1];
            item.position.z = target.filtered_position_camera_m[2];
            item.velocity.x = target.velocity_camera_mps[0];
            item.velocity.y = target.velocity_camera_mps[1];
            item.velocity.z = target.velocity_camera_mps[2];

            if (tracking.selected_track_id && *tracking.selected_track_id == target.track_id) {
                selected_present = true;
                output.selected_observed = target.observed;
            }
        }

        output.has_selected_target = selected_present;
        if (selected_present) output.selected_track_id = *tracking.selected_track_id;
        return output;
    }
} // namespace auto_aim
