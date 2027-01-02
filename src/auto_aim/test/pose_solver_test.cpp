#include "solver/pose_solver.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

namespace {
    auto_aim::PoseSolverConfig config() {
        auto_aim::PoseSolverConfig result;
        result.image_size = {1440, 1080};
        result.camera_matrix = {
            1804.732870826014,
            0,
            699.2553888553208,
            0,
            1801.5524133344552,
            565.5724890898845,
            0,
            0,
            1
        };
        result.distortion = {
            -0.07872401754824426, 0.13600600141212216, -0.0003433336633584451,
            -0.00020620460656843034, -0.011610267305318868
        };
        result.small_armor_width_m = 0.135;
        result.big_armor_width_m = 0.230;
        result.lightbar_length_m = 0.056;
        result.max_reprojection_rms_px = 5;
        return result;
    }

    auto_aim::ArmorDetection detection(auto_aim::ArmorType type, cv::Vec3d translation,
                                       cv::Vec3d rotation = {0.05, -0.1, 0.02}) {
        const auto setup = config();
        const double width =
                type == auto_aim::ArmorType::big ? setup.big_armor_width_m : setup.small_armor_width_m;
        const float half_width = static_cast<float>(width / 2);
        const float half_height = static_cast<float>(setup.lightbar_length_m / 2);
        const std::vector<cv::Point3f> points{
            {-half_width, -half_height, 0},
            {half_width, -half_height, 0},
            {half_width, half_height, 0},
            {-half_width, half_height, 0}
        };
        std::vector<cv::Point2f> projected;
        cv::projectPoints(points, rotation, translation, setup.camera_matrix, setup.distortion,
                          projected);
        auto_aim::ArmorDetection result;
        std::copy(projected.begin(), projected.end(), result.corners.begin());
        result.type = type;
        result.label = "three";
        result.color = "red";
        result.confidence = 0.95F;
        return result;
    }

    TEST(PoseSolverTest, SolvesMultipleArmorTypesAndPreservesDetectionMetadata) {
        auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        const auto poses = solver.solve({
                                            detection(auto_aim::ArmorType::small, {0.1, -0.04, 2.0}),
                                            detection(auto_aim::ArmorType::big, {-0.2, 0.03, 3.0})
                                        },
                                        {1440, 1080});
        ASSERT_EQ(poses.size(), 2U);
        EXPECT_EQ(poses[0].detection.label, "three");
        EXPECT_EQ(poses[0].detection.color, "red");
        EXPECT_NEAR(poses[0].position_camera_m[0], 2.0, 1e-3);
        EXPECT_NEAR(poses[0].position_camera_m[1], -0.1, 1e-3);
        EXPECT_NEAR(poses[0].position_camera_m[2], 0.04, 1e-3);
        EXPECT_NEAR(poses[1].position_camera_m[0], 3.0, 1e-3);
        EXPECT_NEAR(poses[1].position_camera_m[1], 0.2, 1e-3);
        EXPECT_NEAR(poses[1].position_camera_m[2], -0.03, 1e-3);
        const cv::Matx33d optical_to_camera{0, 0, 1, -1, 0, 0, 0, -1, 0};
        cv::Matx33d actual_rotation;
        cv::Matx33d expected_optical_rotation;
        cv::Rodrigues(poses[0].rotation_vector, actual_rotation);
        cv::Rodrigues(cv::Vec3d{0.05, -0.1, 0.02}, expected_optical_rotation);
        const cv::Matx33d pnp_from_armor(0, 1, 0, 0, 0, -1, -1, 0, 0);
        const cv::Matx33d expected_rotation =
                optical_to_camera * expected_optical_rotation * pnp_from_armor;
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column)
                EXPECT_NEAR(actual_rotation(row, column), expected_rotation(row, column), 1e-2);
        }
        EXPECT_LT(poses[0].reprojection_rms_px, 0.1);
        EXPECT_LT(poses[1].reprojection_rms_px, 0.1);
    }

    TEST(PoseSolverTest, FrontFacingArmorUsesOutwardRightUpFrame) {
        auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        const auto poses = solver.solve(
            {detection(auto_aim::ArmorType::small, {0, 0, 2}, {0, 0, 0})}, {1440, 1080});
        ASSERT_EQ(poses.size(), 1U);
        cv::Matx33d rotation;
        cv::Rodrigues(poses[0].rotation_vector, rotation);
        const cv::Matx33d expected(-1, 0, 0, 0, -1, 0, 0, 0, 1);
        EXPECT_LT(cv::norm(rotation - expected), 1e-4);
        EXPECT_NEAR(std::atan2(rotation(2, 1), rotation(2, 2)), 0, 1e-4);
    }

    TEST(PoseSolverTest, SkipsInvalidTargetsWithoutDiscardingValidPose) {
        const auto_aim::PoseSolver solver(config());
        auto unknown = detection(auto_aim::ArmorType::small, {0, 0, 2});
        unknown.type = auto_aim::ArmorType::unknown;
        const auto poses =
                solver.solve({unknown, detection(auto_aim::ArmorType::small, {0, 0, 2})}, {1440, 1080});
        ASSERT_EQ(poses.size(), 1U);
        EXPECT_NEAR(poses.front().position_camera_m[0], 2.0, 1e-3);
    }

    TEST(PoseSolverTest, RefinesObliqueDetectionBeforeApplyingErrorLimit) {
        const auto_aim::PoseSolver solver(config());
        auto target = detection(auto_aim::ArmorType::small, {0, 0, 0.32});
        target.corners = {
            cv::Point2f{344.0F, 352.5F}, cv::Point2f{1094.3F, 502.8F},
            cv::Point2f{1033.8F, 817.3F}, cv::Point2f{290.4F, 667.0F}
        };
        const auto poses = solver.solve({target}, {1440, 1080});
        ASSERT_EQ(poses.size(), 1U);
        EXPECT_NEAR(poses.front().position_camera_m[0], 0.318, 0.02);
        EXPECT_LT(poses.front().reprojection_rms_px, 5.0);
    }

    TEST(PoseSolverTest, AcceptsProportionateCornerErrorAtCloseRange) {
        auto setup = config();
        setup.max_reprojection_rms_px = 6.3;
        const auto_aim::PoseSolver solver(setup);

        auto near = detection(auto_aim::ArmorType::small, {0, 0, 0.32}, {0.06, -0.23, 0.02});
        near.corners[0] += cv::Point2f{30, -18};
        const auto near_poses = solver.solve({near}, setup.image_size);
        ASSERT_EQ(near_poses.size(), 1U);
        EXPECT_GT(near_poses[0].reprojection_rms_px, setup.max_reprojection_rms_px);
        EXPECT_NEAR(near_poses[0].position_camera_m[0], 0.32, 0.02);

        auto far = detection(auto_aim::ArmorType::small, {0, 0, 1.2}, {0.06, -0.23, 0.02});
        far.corners[0] += cv::Point2f{30, -18};
        EXPECT_TRUE(solver.solve({far}, setup.image_size).empty());
    }

    TEST(PoseSolverTest, RejectsBackFacingArmorWithoutDiscardingFrontFacingArmor) {
        const auto_aim::PoseSolver solver(config());
        const auto back_facing = detection(auto_aim::ArmorType::small, {0, 0, 2}, {0, 3.0, 0});
        const auto front_facing = detection(auto_aim::ArmorType::small, {0.1, 0, 2});
        ASSERT_TRUE(solver.solve({back_facing}, {1440, 1080}).empty());
        const auto poses = solver.solve({back_facing, front_facing}, {1440, 1080});
        ASSERT_EQ(poses.size(), 1U);
        EXPECT_NEAR(poses.front().position_camera_m[1], -0.1, 1e-3);
        cv::Matx33d rotation;
        cv::Rodrigues(poses.front().rotation_vector, rotation);
        const cv::Vec3d outward_normal = rotation * cv::Vec3d(1, 0, 0);
        EXPECT_GT(outward_normal.dot(-poses.front().position_camera_m), 0);
    }

    TEST(PoseSolverTest, RecoversPitchAndRollFromTiltedArmor) {
        const auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        const cv::Matx33d optical_to_camera(0, 0, 1, -1, 0, 0, 0, -1, 0);
        const cv::Matx33d pnp_from_armor(0, 1, 0, 0, 0, -1, -1, 0, 0);
        const double yaw = CV_PI - 0.3;
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        const cv::Vec3d optical_position{0.02, -0.01, 1.2};
        for (double pitch_deg: {-30.0, 0.0, 15.0, 30.0, 45.0}) {
            const double pitch = pitch_deg * CV_PI / 180;
            const double cp = std::cos(pitch), sp = std::sin(pitch);
            const cv::Matx33d mounting(-sy, -cy * sp, -cy * cp, cy, -sy * sp, -sy * cp, 0, -cp, sp);
            for (double roll_deg: {-15.0, 0.0, 15.0}) {
                cv::Matx33d roll;
                cv::Rodrigues(cv::Vec3d(roll_deg * CV_PI / 180, 0, 0), roll);
                const cv::Matx33d expected = mounting * pnp_from_armor * roll;
                cv::Vec3d optical_rotation;
                cv::Rodrigues(optical_to_camera.t() * expected * pnp_from_armor.t(),
                              optical_rotation);
                const auto poses = solver.solve(
                    {detection(auto_aim::ArmorType::small, optical_position, optical_rotation)},
                    setup.image_size);
                ASSERT_EQ(poses.size(), 1U) << pitch_deg << " " << roll_deg;
                cv::Matx33d actual;
                cv::Rodrigues(poses[0].rotation_vector, actual);
                EXPECT_LT(cv::norm(actual - expected), 0.02) << pitch_deg << " " << roll_deg;
                EXPECT_LT(
                    cv::norm(poses[0].position_camera_m - optical_to_camera * optical_position),
                    0.002);
                EXPECT_LT(poses[0].reprojection_rms_px, 0.1);
                EXPECT_TRUE(poses[0].yaw_camera_rad.has_value());
            }
        }
    }

    TEST(PoseSolverTest, ExposesPlanarAlternativeForTemporalSelection) {
        const auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        const auto poses = solver.solve(
            {detection(auto_aim::ArmorType::small, {0.02, -0.01, 1.2}, {0.05, -0.1, 0.02})},
            setup.image_size);
        ASSERT_EQ(poses.size(), 1U);
        ASSERT_TRUE(poses[0].alternative.has_value());
        EXPECT_LE(poses[0].reprojection_rms_px, poses[0].alternative->reprojection_rms_px);
        EXPECT_TRUE(poses[0].yaw_camera_rad.has_value());
        EXPECT_TRUE(poses[0].alternative->yaw_camera_rad.has_value());
    }

    TEST(PoseSolverTest, PublishedArmorXAxisAlwaysFacesCamera) {
        const auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        for (double depth: {0.6, 1.2, 2.5}) {
            for (double angle: {-0.45, 0.0, 0.45}) {
                const auto target = detection(auto_aim::ArmorType::small, {0.05, -0.02, depth},
                                              {0.03, angle, 0.02});
                const auto poses = solver.solve({target}, setup.image_size);
                ASSERT_EQ(poses.size(), 1U);
                cv::Matx33d rotation;
                cv::Rodrigues(poses[0].rotation_vector, rotation);
                const cv::Vec3d outward = rotation * cv::Vec3d(1, 0, 0);
                const cv::Vec3d position = poses[0].position_camera_m;
                EXPECT_GT(outward.dot(-position), 0);
            }
        }
    }

    TEST(PoseSolverTest, RejectsCalibrationResolutionMismatch) {
        const auto_aim::PoseSolver solver(config());
        EXPECT_THROW(solver.solve({}, {960, 720}), std::invalid_argument);
    }

    // 远距带像素噪声时 传入参考系旋转后按 15 度倾角先验优化偏航角 避免平面解翻转
    TEST(PoseSolverTest, OptimizesFarRangeYawWithReferenceAttitude) {
        const auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        const cv::Matx33d optical_to_camera(0, 0, 1, -1, 0, 0, 0, -1, 0);
        const cv::Matx33d pnp_from_armor(0, 1, 0, 0, 0, -1, -1, 0, 0);
        const auto yaw_rot = [](double yaw) {
            const double c = std::cos(yaw), s = std::sin(yaw);
            return cv::Matx33d(c, -s, 0, s, c, 0, 0, 0, 1);
        };
        const auto pitch_rot = [](double pitch) {
            const double c = std::cos(pitch), s = std::sin(pitch);
            return cv::Matx33d(c, 0, s, 0, 1, 0, -s, 0, c);
        };
        const auto roll_rot = [](double roll) {
            const double c = std::cos(roll), s = std::sin(roll);
            return cv::Matx33d(1, 0, 0, 0, c, -s, 0, s, c);
        };
        const cv::Matx33d rotation_reference_camera =
            yaw_rot(0.25) * pitch_rot(-0.18) * roll_rot(0.06);

        std::mt19937 rng(2027);
        std::normal_distribution<float> noise(0.0F, 0.8F);
        constexpr double tilt = 15.0 * std::numbers::pi / 180.0;

        for (const std::string &label : {"three", "outpost"}) {
            const double expected_pitch = label == "outpost" ? tilt : -tilt;
            for (double distance_m : {4.0, 5.5}) {
                for (double relative_yaw_deg : {-35.0, 25.0, 40.0}) {
                    const cv::Vec3d position_camera{distance_m, 0.15, -0.1};
                    const cv::Vec3d to_camera_ref =
                        rotation_reference_camera * (-position_camera);
                    const double true_yaw =
                        std::atan2(to_camera_ref[1], to_camera_ref[0]) +
                        relative_yaw_deg * std::numbers::pi / 180.0;
                    const cv::Matx33d r_ref_armor =
                        yaw_rot(true_yaw) * pitch_rot(expected_pitch);
                    const cv::Matx33d r_cam_armor =
                        rotation_reference_camera.t() * r_ref_armor;
                    cv::Vec3d optical_rotation;
                    cv::Rodrigues(optical_to_camera.t() * r_cam_armor * pnp_from_armor.t(),
                                  optical_rotation);
                    auto target = detection(auto_aim::ArmorType::small,
                                            optical_to_camera.t() * position_camera,
                                            optical_rotation);
                    target.label = label;
                    for (auto &corner : target.corners)
                        corner += cv::Point2f(noise(rng), noise(rng));

                    const auto poses = solver.solve({target}, setup.image_size,
                                                    rotation_reference_camera);
                    ASSERT_EQ(poses.size(), 1U);
                    EXPECT_FALSE(poses[0].alternative.has_value());
                    cv::Matx33d solved_cam_armor;
                    cv::Rodrigues(poses[0].rotation_vector, solved_cam_armor);
                    const cv::Matx33d solved_ref_armor =
                        rotation_reference_camera * solved_cam_armor;
                    const cv::Vec3d normal = solved_ref_armor * cv::Vec3d(1, 0, 0);
                    const double solved_yaw = std::atan2(normal[1], normal[0]);
                    const double yaw_error = std::abs(
                        std::remainder(solved_yaw - true_yaw, 2.0 * std::numbers::pi));
                    EXPECT_LT(yaw_error, 0.18) << label << " d=" << distance_m
                                               << " yaw=" << relative_yaw_deg;
                    const double expected_nz = -std::sin(expected_pitch);
                    EXPECT_NEAR(normal[2], expected_nz, 1e-6);
                }
            }
        }
    }

    // 平衡步兵大装甲板倾角不固定 传入参考系旋转时保持六自由度解算结果
    TEST(PoseSolverTest, SkipsReferenceYawOptimizationForBalanceInfantry) {
        const auto setup = config();
        const auto_aim::PoseSolver solver(setup);
        const cv::Matx33d optical_to_camera(0, 0, 1, -1, 0, 0, 0, -1, 0);
        const cv::Matx33d pnp_from_armor(0, 1, 0, 0, 0, -1, -1, 0, 0);
        // 构造无倾角的平衡步兵大装甲板 若被强行固定为 15 度法向 z 会偏离 0
        const cv::Matx33d r_cam_armor(-1, 0, 0, 0, -1, 0, 0, 0, 1);
        cv::Vec3d optical_rotation;
        cv::Rodrigues(optical_to_camera.t() * r_cam_armor * pnp_from_armor.t(),
                      optical_rotation);
        auto target = detection(auto_aim::ArmorType::big, {0.0, 0.0, 2.0}, optical_rotation);
        target.label = "three";

        const auto poses = solver.solve({target}, setup.image_size, cv::Matx33d::eye());
        ASSERT_EQ(poses.size(), 1U);
        cv::Matx33d solved_cam_armor;
        cv::Rodrigues(poses[0].rotation_vector, solved_cam_armor);
        const cv::Vec3d normal = solved_cam_armor * cv::Vec3d(1, 0, 0);
        EXPECT_NEAR(normal[2], 0.0, 0.03);
    }
} // namespace
