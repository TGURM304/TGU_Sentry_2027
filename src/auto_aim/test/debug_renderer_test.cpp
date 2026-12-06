#include "debug/debug_renderer.hpp"

#include <gtest/gtest.h>

namespace auto_aim {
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
}
