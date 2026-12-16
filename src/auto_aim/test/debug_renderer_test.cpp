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
        snapshot.fire_control = DebugFireControl{
            true, true, "READY", 0, 0.087, cv::Vec2d{0.01, -0.005}};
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

    TEST(DebugRenderer, ProjectsMotionDirectionAndScalesLengthBySpeed) {
        DebugRendererConfig config{640, 160};
        config.camera_matrix = {600, 0, 320, 0, 600, 240, 0, 0, 1};
        DebugRenderer renderer(config);
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        cv::Mat output;

        // 相机机体系 Y 向左 Z 向上 箭头长度随三维速度线性增加
        snapshot.selected_motion = DebugMotion{{2, 0, 0}, {0, 1, 0}};
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(240, 310), cv::Vec3b(50, 240, 250));
        EXPECT_EQ(output.at<cv::Vec3b>(240, 290), cv::Vec3b(0, 0, 0));
        snapshot.selected_motion->velocity_camera_mps = {0, 2, 0};
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(240, 290), cv::Vec3b(50, 240, 250));

        snapshot.selected_motion->velocity_camera_mps = {0, 0, 1};
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(230, 320), cv::Vec3b(50, 240, 250));
        snapshot.selected_motion->velocity_camera_mps = {0, 0, 0};
        renderer.render(image, {}, {}, snapshot, output);
        EXPECT_EQ(output.at<cv::Vec3b>(230, 320), cv::Vec3b(0, 0, 0));
        EXPECT_EQ(cv::countNonZero(image.reshape(1)), 0);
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

    TEST(DebugRenderer, CuboidCenterHasNoCoordinateAxesAcrossYawWrap) {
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
            EXPECT_EQ(output.at<cv::Vec3b>(240, 320), cv::Vec3b(0, 0, 0));
            EXPECT_EQ(output.at<cv::Vec3b>(240, 310), cv::Vec3b(0, 0, 0));
        }
    }

    TEST(DebugRenderer, DrawsFireControlStatusInSidePanel) {
        DebugRendererConfig config{640, 320};
        config.show_status = false;
        config.show_performance = false;
        config.show_diagnostics = false;
        DebugRenderer renderer(config);
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(0));
        DebugSnapshot snapshot;
        snapshot.camera_connected = true;
        snapshot.stale = false;
        snapshot.fire_control = DebugFireControl{
            true, true, "READY", 0, 0.087, cv::Vec2d{0.01, -0.01}};
        cv::Mat fire_output;
        renderer.render(image, {}, {}, snapshot, fire_output);

        snapshot.fire_control->permitted = false;
        snapshot.fire_control->reason = "OFF TARGET";
        cv::Mat hold_output;
        renderer.render(image, {}, {}, snapshot, hold_output);

        const cv::Rect panel(640, 0, 320, 480);
        cv::Mat diff;
        cv::absdiff(fire_output(panel), hold_output(panel), diff);
        EXPECT_GT(cv::countNonZero(diff.reshape(1)), 0);
    }
} // namespace auto_aim
