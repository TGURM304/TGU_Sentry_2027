#include "detector/corner_refiner.hpp"

#include <cmath>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

namespace auto_aim {
    namespace {
        CornerRefinerConfig enabled_config() {
            CornerRefinerConfig config;
            config.enabled = true;
            return config;
        }

        // 黑色背景上画两条竖直白色灯条 模拟一块正对相机的装甲板
        cv::Mat armor_image() {
            cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
            cv::rectangle(image, {200, 150, 12, 180}, cv::Scalar(255, 255, 255), cv::FILLED);
            cv::rectangle(image, {300, 150, 12, 180}, cv::Scalar(255, 255, 255), cv::FILLED);
            return image;
        }

        void expect_near(const cv::Point2f &actual, const cv::Point2f &expected) {
            EXPECT_NEAR(actual.x, expected.x, 1.5F);
            EXPECT_NEAR(actual.y, expected.y, 1.5F);
        }
    } // namespace

    // 网络角点只有几像素偏差时 用灯条端点替换后应回到灯条的真实边界
    TEST(CornerRefinerTest, SnapsOffsetCornersToLightbarEndpoints) {
        const auto image = armor_image();
        const std::array<cv::Point2f, 4> network_corners{
            cv::Point2f(204, 154), cv::Point2f(308, 154),
            cv::Point2f(308, 326), cv::Point2f(204, 326)
        };
        const auto refined = refine_corners(image, network_corners, enabled_config());
        expect_near(refined[0], {206, 150});
        expect_near(refined[1], {306, 150});
        expect_near(refined[2], {306, 330});
        expect_near(refined[3], {206, 330});
    }

    // 装甲板在图像中倾斜时 灯条端点仍然给出四个顶点
    TEST(CornerRefinerTest, RefinesRotatedArmor) {
        cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
        const auto fill_bar = [&](const cv::RotatedRect &bar) {
            cv::Point2f corners[4];
            bar.points(corners);
            std::vector<cv::Point> polygon(4);
            for (int index = 0; index < 4; ++index)
                polygon[index] = {cvRound(corners[index].x), cvRound(corners[index].y)};
            cv::fillConvexPoly(image, polygon, cv::Scalar(255, 255, 255));
        };
        // 两根灯条沿 20 度方向排布 灯条长轴与连线垂直 构成一张倾斜的装甲板
        const double tilt = 20.0 * CV_PI / 180.0;
        const cv::Point2f left_center(240, 200);
        const cv::Point2f right_center =
                left_center + cv::Point2f(160.0F * static_cast<float>(std::cos(tilt)),
                                          160.0F * static_cast<float>(std::sin(tilt)));
        fill_bar(cv::RotatedRect(left_center, {14, 170}, 20));
        fill_bar(cv::RotatedRect(right_center, {14, 170}, 20));

        const std::array<cv::Point2f, 4> network_corners{
            cv::Point2f(271, 123), cv::Point2f(417, 178),
            cv::Point2f(421, 276), cv::Point2f(275, 221)
        };
        const auto refined = refine_corners(image, network_corners, enabled_config());
        // 灯条长轴与板面顶边垂直 顶边倾角应回到 20 度
        const double refined_tilt =
                std::atan2(refined[1].y - refined[0].y, refined[1].x - refined[0].x);
        EXPECT_NEAR(refined_tilt, tilt, 0.05);
        // 顶边长度由两灯条中心距决定 与网络框的宽度相差不应超过一个灯条宽度
        EXPECT_NEAR(cv::norm(refined[1] - refined[0]), 160.0, 8.0);
    }

    // 视野里另有一条孤立灯条时 不能把装甲板的灯条配错
    TEST(CornerRefinerTest, IgnoresUnrelatedLightbar) {
        auto image = armor_image();
        cv::rectangle(image, {380, 160, 12, 160}, cv::Scalar(255, 255, 255), cv::FILLED);
        const std::array<cv::Point2f, 4> network_corners{
            cv::Point2f(204, 154), cv::Point2f(308, 154),
            cv::Point2f(308, 326), cv::Point2f(204, 326)
        };
        const auto refined = refine_corners(image, network_corners, enabled_config());
        expect_near(refined[1], {306, 150});
    }

    // 没有任何灯条时保留网络角点 不产生部分修正
    TEST(CornerRefinerTest, KeepsCornersWhenNoLightbarFound) {
        const cv::Mat image(480, 640, CV_8UC3, cv::Scalar(30, 30, 30));
        const std::array<cv::Point2f, 4> network_corners{
            cv::Point2f(204, 154), cv::Point2f(308, 154),
            cv::Point2f(308, 326), cv::Point2f(204, 326)
        };
        const auto refined = refine_corners(image, network_corners, enabled_config());
        for (std::size_t index = 0; index < 4; ++index)
            EXPECT_EQ(refined[index], network_corners[index]);
    }

    // 关闭开关时完全跳过 灯条信息不参与角点
    TEST(CornerRefinerTest, DisabledConfigKeepsCorners) {
        const auto image = armor_image();
        const std::array<cv::Point2f, 4> network_corners{
            cv::Point2f(204, 154), cv::Point2f(308, 154),
            cv::Point2f(308, 326), cv::Point2f(204, 326)
        };
        CornerRefinerConfig config;
        const auto refined = refine_corners(image, network_corners, config);
        for (std::size_t index = 0; index < 4; ++index)
            EXPECT_EQ(refined[index], network_corners[index]);
    }

    // 逐块修正时只改角点 类别和置信度保持网络输出
    TEST(CornerRefinerTest, RefinesDetectionsInPlace) {
        const auto image = armor_image();
        std::vector<ArmorDetection> detections(1);
        detections[0].corners = {
            cv::Point2f(204, 154), cv::Point2f(308, 154),
            cv::Point2f(308, 326), cv::Point2f(204, 326)
        };
        detections[0].label = "three";
        detections[0].color = "red";
        detections[0].confidence = 0.87F;
        refine_detections(image, detections, enabled_config());
        expect_near(detections[0].corners[0], {206, 150});
        EXPECT_EQ(detections[0].label, "three");
        EXPECT_EQ(detections[0].color, "red");
        EXPECT_FLOAT_EQ(detections[0].confidence, 0.87F);
    }
} // namespace auto_aim
