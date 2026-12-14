#include "debug/debug_renderer.hpp"

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <cmath>

namespace auto_aim {
    TEST(DebugRenderer, ObservationAnglesUseCameraBodyAxes) {
        const auto left_up = observation_angles_camera({1.0, 1.0, 1.0});
        ASSERT_TRUE(left_up);
        EXPECT_NEAR((*left_up)[0], CV_PI / 4, 1e-12);
        EXPECT_NEAR((*left_up)[1], std::atan2(1.0, std::sqrt(2.0)), 1e-12);

        const auto right_down = observation_angles_camera({1.0, -1.0, -1.0});
        ASSERT_TRUE(right_down);
        EXPECT_NEAR((*right_down)[0], -CV_PI / 4, 1e-12);
        EXPECT_NEAR((*right_down)[1], -std::atan2(1.0, std::sqrt(2.0)), 1e-12);

        EXPECT_FALSE(observation_angles_camera({0.0, 0.0, 0.0}));
        EXPECT_FALSE(observation_angles_camera({1.0, std::nan(""), 0.0}));
    }

    TEST(DebugRenderer, PreservesCameraImageAndDrawsPanel) {
        DebugRenderer renderer({320, 160});
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar(23, 42, 91));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        snapshot.image_width = image.cols;
        snapshot.image_height = image.rows;
        cv::Mat output;
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_EQ(output.cols, 480);
        EXPECT_EQ(output.rows, 240);
        EXPECT_EQ(image.at<cv::Vec3b>(0, 0), cv::Vec3b(23, 42, 91));
        EXPECT_EQ(image.at<cv::Vec3b>(479, 639), cv::Vec3b(23, 42, 91));
    }

    TEST(DebugRenderer, DisconnectionHidesPreviousImage) {
        DebugRenderer renderer({320, 160});
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar(23, 42, 91));
        cv::Mat output;
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        renderer.render(image, {}, {}, snapshot, output);
        snapshot.camera_connected = false;
        snapshot.stale = true;
        renderer.render({}, {}, {}, snapshot, output);
        EXPECT_EQ(output.cols, 480);
        EXPECT_EQ(output.rows, 240);
        EXPECT_EQ(output.at<cv::Vec3b>(0, 0), cv::Vec3b(19, 22, 27));
    }

    TEST(DebugRenderer, MarksOutwardDepthAndProjectsRightUpAxes) {
        DebugRendererConfig config{640, 160};
        config.camera_matrix = {600, 0, 320, 0, 600, 240, 0, 0, 1};
        DebugRenderer renderer(config);
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;

        // 装甲板绕光学 Y 轴转 30 度，局部 Y 朝右，Z 朝上
        const double c = std::sqrt(3.0) / 2.0;
        const cv::Matx33d rotation_optical(c, 0, 0.5, 0, 1, 0, -0.5, 0, c);
        const cv::Matx33d optical_to_camera(0, 0, 1, -1, 0, 0, 0, -1, 0);
        ArmorPose pose;
        pose.position_camera_m = {1, 0, 0};
        const cv::Matx33d pnp_from_armor(0, 1, 0, 0, 0, -1, -1, 0, 0);
        cv::Rodrigues(optical_to_camera * rotation_optical * pnp_from_armor, pose.rotation_vector);
        cv::Mat output;
        renderer.render(image, {}, {pose}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(240, 320), cv::Vec3b(0, 0, 255));
        EXPECT_EQ(output.at<cv::Vec3b>(240, 333), cv::Vec3b(0, 255, 0));
        EXPECT_EQ(output.at<cv::Vec3b>(225, 320), cv::Vec3b(255, 0, 0));
        EXPECT_EQ(cv::countNonZero(image.reshape(1)), 0);

        // 缩放后的坐标轴应与相机图像使用相同比例
        config.image_width = 320;
        DebugRenderer scaled_renderer(config);
        scaled_renderer.render(image, {}, {pose}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(120, 160), cv::Vec3b(0, 0, 255));
        EXPECT_EQ(output.at<cv::Vec3b>(120, 166), cv::Vec3b(0, 255, 0));
        EXPECT_EQ(output.at<cv::Vec3b>(112, 160), cv::Vec3b(255, 0, 0));
    }

    TEST(DebugRenderer, SeparatesModelAndFutureOutlineFromObservation) {
        DebugRendererConfig config{640, 160};
        config.camera_matrix = {600, 0, 320, 0, 600, 240, 0, 0, 1};
        DebugRenderer renderer(config);
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        snapshot.model_armors.push_back({{2, 0, 0}, {0, -1, 0}, {0, 0, 1},
                                         0, ArmorType::small, true});
        snapshot.predicted_armor = DebugModelArmor{
            {2, -0.3, 0}, {0, -1, 0}, {0, 0, 1}, 0, ArmorType::small, true};
        snapshot.prediction_horizon_s = 0.5;
        cv::Mat output;
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_GT(cv::countNonZero(output(cv::Rect(295, 215, 50, 50)).reshape(1)), 0);
        EXPECT_GT(cv::countNonZero(output(cv::Rect(385, 215, 50, 50)).reshape(1)), 0);
        EXPECT_EQ(cv::countNonZero(image.reshape(1)), 0);
        snapshot.stale = true;
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(240, 299), cv::Vec3b(19, 22, 27));
    }

    TEST(DebugRenderer, CuboidUsesConfiguredBodyDimensions) {
        DebugRendererConfig config{640, 160};
        config.camera_matrix = {600, 0, 320, 0, 600, 240, 0, 0, 1};
        config.small_armor_width_m = 0.120;
        config.small_armor_height_m = 0.100;
        config.big_armor_width_m = 0.240;
        config.big_armor_height_m = 0.160;
        DebugRenderer renderer(config);
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        ArmorPose pose;
        pose.position_camera_m = {1, 0, 0};
        const cv::Matx33d rotation(-1, 0, 0, 0, -1, 0, 0, 0, 1);
        cv::Rodrigues(rotation, pose.rotation_vector);
        cv::Mat output;

        pose.detection.type = ArmorType::small;
        renderer.render(image, {}, {pose}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(240, 248), cv::Vec3b(0, 0, 0));
        EXPECT_EQ(output.at<cv::Vec3b>(192, 320), cv::Vec3b(0, 0, 0));

        pose.detection.type = ArmorType::big;
        renderer.render(image, {}, {pose}, snapshot, output);
        const auto side_edge = output.at<cv::Vec3b>(240, 248);
        const auto top_edge = output.at<cv::Vec3b>(192, 320);
        EXPECT_GT(side_edge[1], 120);
        EXPECT_GT(side_edge[2], 200);
        EXPECT_GT(top_edge[1], 120);
        EXPECT_GT(top_edge[2], 200);
    }

    TEST(DebugRenderer, OutwardMarkerRemainsStableAcrossYawWrap) {
        DebugRendererConfig config{640, 160};
        config.camera_matrix = {600, 0, 320, 0, 600, 240, 0, 0, 1};
        DebugRenderer renderer(config);
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        cv::Mat output;

        for (double yaw_degrees: {179.0, -179.0}) {
            const double yaw = yaw_degrees * CV_PI / 180;
            const double c = std::cos(yaw);
            const double s = std::sin(yaw);
            const cv::Matx33d rotation(c, -s, 0, s, c, 0, 0, 0, 1);
            ArmorPose pose;
            pose.position_camera_m = {1, 0, 0};
            cv::Rodrigues(rotation, pose.rotation_vector);
            renderer.render(image, {}, {pose}, snapshot, output);
            EXPECT_EQ(output.at<cv::Vec3b>(240, 320), cv::Vec3b(0, 0, 255));
            EXPECT_EQ(output.at<cv::Vec3b>(240, 310), cv::Vec3b(0, 0, 0));
        }
    }
} // namespace auto_aim
