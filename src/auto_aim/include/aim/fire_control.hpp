#pragma once

#include <cstdint>
#include <optional>

#include <opencv2/core.hpp>

namespace auto_aim {
    struct FireControlConfig {
        bool enabled = true;
        double judge_distance_m = 3.0;
        double near_tolerance_rad = 0.087;
        double far_tolerance_rad = 0.035;
        double max_image_age_s = 0.10;
    };

    struct FireControlInput {
        bool observed = false;
        bool solution_valid = false;
        std::uint64_t track_id = 0;
        double image_age_s = 0.0;
        double target_distance_m = 0.0;
        cv::Vec2d ballistic_yaw_pitch_rad{0, 0};
        // 最新反馈的枪口姿态 无新鲜反馈时禁止发射
        std::optional<cv::Vec2d> current_yaw_pitch_rad;
    };

    // 基于观测状态、解算有效性、数据时效、指令稳定性与到位误差判定是否允许发射
    class FireController {
    public:
        explicit FireController(FireControlConfig config);

        void reset();

        bool evaluate(const FireControlInput &input);

    private:
        FireControlConfig config_;
        std::optional<std::uint64_t> last_track_id_;
        std::optional<cv::Vec2d> last_command_rad_;
    };
} // namespace auto_aim
