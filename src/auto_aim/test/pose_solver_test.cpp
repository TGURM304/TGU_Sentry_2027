#include "solver/pose_solver.hpp"

#include <algorithm>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

namespace {
    auto_aim::PoseSolverConfig config() {
        auto_aim::PoseSolverConfig result;
        result.image_size = {1440, 1080};
        result.camera_matrix = {1804.732870826014, 0, 699.2553888553208,
                                0, 1801.5524133344552, 565.5724890898845,
                                0, 0, 1};
        result.distortion = {-0.07872401754824426, 0.13600600141212216,
                             -0.0003433336633584451, -0.00020620460656843034,
                             -0.011610267305318868};
        result.small_armor_width_m = 0.135;
        result.big_armor_width_m = 0.230;
        result.lightbar_length_m = 0.056;
        result.max_reprojection_rms_px = 5;
        return result;
    }

    auto_aim::ArmorDetection detection(auto_aim::ArmorType type, cv::Vec3d translation) {
        const auto setup = config();
        const double width = type == auto_aim::ArmorType::big
                                 ? setup.big_armor_width_m : setup.small_armor_width_m;
        const float half_width = static_cast<float>(width / 2);
        const float half_height = static_cast<float>(setup.lightbar_length_m / 2);
        const std::vector<cv::Point3f> points{
            {-half_width, -half_height, 0}, {half_width, -half_height, 0},
            {half_width, half_height, 0}, {-half_width, half_height, 0}
        };
        const cv::Vec3d rotation{0.05, -0.1, 0.02};
        std::vector<cv::Point2f> projected;
        cv::projectPoints(points, rotation, translation, setup.camera_matrix,
                          setup.distortion, projected);
        auto_aim::ArmorDetection result;
        std::copy(projected.begin(), projected.end(), result.corners.begin());
        result.type = type;
        result.label = "three";
        result.color = "red";
        result.confidence = 0.95F;
        return result;
    }

    TEST(PoseSolverTest, SolvesMultipleArmorTypesAndPreservesDetectionMetadata) {
        const auto_aim::PoseSolver solver(config());
        const auto poses = solver.solve({
            detection(auto_aim::ArmorType::small, {0.1, -0.04, 2.0}),
            detection(auto_aim::ArmorType::big, {-0.2, 0.03, 3.0})
        }, {1440, 1080});
        ASSERT_EQ(poses.size(), 2U);
        EXPECT_EQ(poses[0].detection.label, "three");
        EXPECT_EQ(poses[0].detection.color, "red");
        EXPECT_NEAR(poses[0].position_camera_m[0], 2.0, 1e-3);
        EXPECT_NEAR(poses[0].position_camera_m[1], -0.1, 1e-3);
        EXPECT_NEAR(poses[0].position_camera_m[2], 0.04, 1e-3);
        EXPECT_NEAR(poses[1].position_camera_m[0], 3.0, 1e-3);
        EXPECT_NEAR(poses[1].position_camera_m[1], 0.2, 1e-3);
        EXPECT_NEAR(poses[1].position_camera_m[2], -0.03, 1e-3);
        const cv::Matx33d optical_to_camera{0, 0, 1,
                                             -1, 0, 0,
                                              0, -1, 0};
        cv::Matx33d actual_rotation;
        cv::Matx33d expected_optical_rotation;
        cv::Rodrigues(poses[0].rotation_vector, actual_rotation);
        cv::Rodrigues(cv::Vec3d{0.05, -0.1, 0.02}, expected_optical_rotation);
        const cv::Matx33d expected_rotation = optical_to_camera * expected_optical_rotation;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column)
                EXPECT_NEAR(actual_rotation(row, column), expected_rotation(row, column), 1e-2);
        }
        EXPECT_LT(poses[0].reprojection_rms_px, 0.1);
        EXPECT_LT(poses[1].reprojection_rms_px, 0.1);
    }

    TEST(PoseSolverTest, SkipsInvalidTargetsWithoutDiscardingValidPose) {
        const auto_aim::PoseSolver solver(config());
        auto unknown = detection(auto_aim::ArmorType::small, {0, 0, 2});
        unknown.type = auto_aim::ArmorType::unknown;
        auto degenerate = detection(auto_aim::ArmorType::small, {0, 0, 2});
        degenerate.corners.fill({100, 100});
        const auto poses = solver.solve({
            unknown, degenerate, detection(auto_aim::ArmorType::small, {0, 0, 2})
        }, {1440, 1080});
        ASSERT_EQ(poses.size(), 1U);
        EXPECT_NEAR(poses.front().position_camera_m[0], 2.0, 1e-3);
    }

    TEST(PoseSolverTest, RefinesObliqueDetectionBeforeApplyingErrorLimit) {
        const auto_aim::PoseSolver solver(config());
        auto target = detection(auto_aim::ArmorType::small, {0, 0, 0.32});
        target.corners = {
            cv::Point2f{344.0F, 352.5F},
            cv::Point2f{1094.3F, 502.8F},
            cv::Point2f{1033.8F, 817.3F},
            cv::Point2f{290.4F, 667.0F}
        };
        const auto poses = solver.solve({target}, {1440, 1080});
        ASSERT_EQ(poses.size(), 1U);
        EXPECT_NEAR(poses.front().position_camera_m[0], 0.318, 0.02);
        EXPECT_LT(poses.front().reprojection_rms_px, 5.0);
    }

    TEST(PoseSolverTest, RejectsCalibrationResolutionMismatch) {
        const auto_aim::PoseSolver solver(config());
        EXPECT_THROW(solver.solve({}, {960, 720}), std::invalid_argument);
    }
}
