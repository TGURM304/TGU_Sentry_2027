#include "detector/detector.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <gtest/gtest.h>
#include <openvino/opsets/opset13.hpp>
#include <openvino/pass/serialize.hpp>

namespace {
    class DetectorTest : public testing::Test {
    protected:
        void SetUp() override {
            directory =
                    std::filesystem::temp_directory_path() /
                    ("tgu-detector-test-" +
                     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
            std::filesystem::create_directories(directory);
            config.model_path = (directory / "model.xml").string();
            config.device = "CPU";
            config.output.class_offset = 11;
            config.output.color_offset = 9;
            config.output.score_offset = 8;
            config.output.score_sigmoid = true;
            config.output.keypoint_order = {0, 3, 2, 1};
            config.colors = {"blue", "red"};
            config.classes = {
                {"one", auto_aim::ArmorType::big, true},
                {"three", auto_aim::ArmorType::small, true},
                {"not_armor", auto_aim::ArmorType::unknown, false}
            };
            predictions = {
                10, 20, 10, 40, 30, 40, 30, 20, 4, 3, 0, 3, 0, 0,
                10, 20, 10, 40, 30, 40, 30, 20, 3, 3, 0, 3, 0, 0,
                60, 20, 60, 40, 80, 40, 80, 20, 4, 0, 3, 0, 0, 3
            };
        }

        void TearDown() override {
            std::filesystem::remove_all(directory);
        }

        void save_model(std::size_t columns = 14, bool channels_first = false,
                        bool read_red = false) {
            using namespace ov::opset13;
            auto input = std::make_shared<Parameter>(ov::element::f32, ov::Shape{1, 3, 100, 100});
            const auto values =
                    Constant::create(ov::element::f32, ov::Shape{1, 3, columns}, predictions);
            const auto axes = Constant::create(ov::element::i64, ov::Shape{4}, {0, 1, 2, 3});
            const auto zero = Constant::create(ov::element::f32, ov::Shape{}, {0});
            std::shared_ptr<ov::Node> dependency =
                    std::make_shared<Multiply>(std::make_shared<ReduceSum>(input, axes), zero);
            if (read_red) {
                const auto index = Constant::create(ov::element::i64, ov::Shape{}, {0});
                const auto axis = Constant::create(ov::element::i64, ov::Shape{}, {1});
                const auto red = std::make_shared<Gather>(input, index, axis);
                const auto red_axes = Constant::create(ov::element::i64, ov::Shape{3}, {0, 1, 2});
                dependency = std::make_shared<ReduceMean>(red, red_axes);
            }
            auto output = std::make_shared<Add>(values, dependency);
            ov::Output<ov::Node> prediction = output;
            if (channels_first) {
                const auto order = Constant::create(ov::element::i64, ov::Shape{3}, {0, 2, 1});
                prediction = std::make_shared<Transpose>(output, order);
            }
            auto model = std::make_shared<ov::Model>(ov::OutputVector{prediction},
                                                     ov::ParameterVector{input});
            ov::pass::Serialize(config.model_path, (directory / "model.bin").string())
                    .run_on_model(model);
        }

        std::filesystem::path directory;
        auto_aim::DetectorConfig config;
        std::vector<float> predictions;
    };

    TEST_F(DetectorTest, RestoresCoordinatesMapsClassesAndSuppressesDuplicates) {
        save_model();
        auto detector = auto_aim::make_detector(config);
        const cv::Mat image(100, 200, CV_8UC3, cv::Scalar::all(0));
        const auto result = detector->detect(image);
        ASSERT_EQ(result.size(), 1U);
        EXPECT_EQ(result[0].label, "one");
        EXPECT_EQ(result[0].color, "blue");
        EXPECT_EQ(result[0].type, auto_aim::ArmorType::big);
        EXPECT_NEAR(result[0].confidence, 0.9820138, 1e-5);
        EXPECT_EQ(result[0].corners[0], cv::Point2f(20, 40));
        EXPECT_EQ(result[0].corners[1], cv::Point2f(60, 40));
        EXPECT_EQ(result[0].corners[2], cv::Point2f(60, 80));
        EXPECT_EQ(result[0].corners[3], cv::Point2f(20, 80));
        // 复用输入张量，验证竖图和内存不连续的裁剪图像
        const cv::Mat backing(220, 120, CV_8UC3, cv::Scalar::all(0));
        const auto portrait = detector->detect(backing(cv::Rect(0, 0, 100, 200)));
        ASSERT_EQ(portrait.size(), 1U);
        EXPECT_EQ(portrait[0].corners[0], cv::Point2f(20, 40));
    }

    TEST_F(DetectorTest, SupportsChangedInputSizeAndRejectsInvalidImages) {
        save_model();
        auto detector = auto_aim::make_detector(config);
        EXPECT_THROW(detector->detect(cv::Mat{}), std::invalid_argument);
        EXPECT_THROW(detector->detect(cv::Mat(10, 10, CV_8UC1)), std::invalid_argument);
        EXPECT_FALSE(detector->detect(cv::Mat(100, 100, CV_8UC3, cv::Scalar::all(0))).empty());
    }

    TEST_F(DetectorTest, RejectsIncompatibleModelAndInvalidThresholds) {
        save_model();
        config.colors.push_back("off");
        EXPECT_THROW(auto_aim::make_detector(config), std::invalid_argument);
        config.colors.pop_back();
        config.confidence_threshold = std::numeric_limits<float>::quiet_NaN();
        EXPECT_THROW(auto_aim::make_detector(config), std::invalid_argument);
    }

    TEST_F(DetectorTest, HandlesNoDetectionsAndInvalidOutputValues) {
        predictions[8] = std::numeric_limits<float>::quiet_NaN();
        predictions[14 + 8] = -10;
        save_model();
        auto detector = auto_aim::make_detector(config);
        EXPECT_TRUE(detector->detect(cv::Mat(100, 100, CV_8UC3, cv::Scalar::all(0))).empty());
    }

    TEST_F(DetectorTest, ResolvesConfigurationPaths) {
        std::ofstream yaml(directory / "config.yaml");
        yaml << "model_path: model.xml\ncolors: [blue, red]\n"
                "classes:\n  - {label: three, type: small}\n";
        yaml.close();
        const auto loaded = auto_aim::load_detector_config((directory / "config.yaml").string());
        EXPECT_EQ(loaded.model_path, config.model_path);
        ASSERT_EQ(loaded.classes.size(), 1U);
        EXPECT_EQ(loaded.classes[0].type, auto_aim::ArmorType::small);
    }

    TEST_F(DetectorTest, SupportsTransposedJointClassesAndCenteredPadding) {
        config.colors.clear();
        config.classes[0].color = "red";
        config.output.channels_first = true;
        config.output.class_offset = 4;
        config.output.keypoint_offset = 7;
        config.output.keypoint_order = {0, 1, 2, 3};
        config.output.color_offset = -1;
        config.output.score_offset = -1;
        config.output.score_sigmoid = false;
        config.center_padding = true;
        predictions = {
            0, 0, 0, 0, .95F, .02F, .01F, 10, 40, 30, 40, 30, 60, 10, 60,
            0, 0, 0, 0, .10F, .02F, .01F, 10, 40, 30, 40, 30, 60, 10, 60,
            0, 0, 0, 0, .01F, .02F, .95F, 60, 40, 80, 40, 80, 60, 60, 60
        };
        save_model(15, true);
        auto detector = auto_aim::make_detector(config);
        const auto result = detector->detect(cv::Mat(100, 200, CV_8UC3, cv::Scalar::all(0)));
        ASSERT_EQ(result.size(), 1U);
        EXPECT_EQ(result[0].color, "red");
        EXPECT_EQ(result[0].label, "one");
        EXPECT_FLOAT_EQ(result[0].confidence, .95F);
        EXPECT_EQ(result[0].corners[0], cv::Point2f(20, 30));
        EXPECT_EQ(result[0].corners[2], cv::Point2f(60, 70));
    }

    TEST_F(DetectorTest, PreprocessingConvertsColorsNormalizesAndClearsPadding) {
        save_model(14, false, true);
        auto detector = auto_aim::make_detector(config);
        const auto square = detector->detect(cv::Mat(100, 100, CV_8UC3, cv::Scalar(20, 70, 255)));
        ASSERT_EQ(square.size(), 1U);
        EXPECT_NEAR(square[0].confidence, 1.0F / (1.0F + std::exp(-5.0F)), 1e-5);
        const auto wide = detector->detect(cv::Mat(100, 200, CV_8UC3, cv::Scalar(20, 70, 255)));
        ASSERT_EQ(wide.size(), 1U);
        EXPECT_NEAR(wide[0].confidence, 1.0F / (1.0F + std::exp(-4.5F)), 1e-5);
    }

    TEST_F(DetectorTest, RejectsDegenerateAndNonconvexCorners) {
        config.output.keypoint_order = {0, 1, 2, 3};
        const std::array<std::array < float, 8>, 6 > invalid_corners{
                                                     {
                                                         {10, 10, 20, 20, 30, 30, 40, 40},
                                                         {10, 10, 30, 10, 30, 10, 10, 30},
                                                         {10, 10, 10, 10, 10, 10, 10, 10},
                                                         {10, 10, 30, 30, 30, 10, 10, 30},
                                                         {10, 10, 30, 10, 15, 15, 10, 30},
                                                         {10, 10, 20, 10, 30, 10, 10, 30}
                                                     }
                                                 };
        for (std::size_t index = 0; index < invalid_corners.size(); ++index) {
            SCOPED_TRACE(index);
            const auto &corners = invalid_corners[index];
            predictions.assign(corners.begin(), corners.end());
            predictions.insert(predictions.end(), {4, 3, 0, 3, 0, 0});
            predictions.resize(42, 0);
            save_model();
            auto detector = auto_aim::make_detector(config);
            EXPECT_TRUE(detector->detect(cv::Mat(100, 100, CV_8UC3, cv::Scalar::all(0))).empty());
        }
    }

    TEST_F(DetectorTest, PreservesValidCornerOrderAcrossRotationAndPerspective) {
        config.output.keypoint_order = {0, 1, 2, 3};
        const std::array<std::array < float, 8>, 4 > valid_corners{
                                                     {
                                                         {-5, 10, 35, 15, 25, 40, 0, 30},
                                                         {20, 5, 35, 20, 20, 35, 5, 20},
                                                         {10, 10, 10, 30, 30, 30, 30, 10},
                                                         {10, 10, 10.25F, 10, 10.25F, 10.25F, 10, 10.25F}
                                                     }
                                                 };
        for (std::size_t index = 0; index < valid_corners.size(); ++index) {
            SCOPED_TRACE(index);
            const auto &corners = valid_corners[index];
            predictions.assign(corners.begin(), corners.end());
            predictions.insert(predictions.end(), {4, 3, 0, 3, 0, 0});
            predictions.resize(42, 0);
            save_model();
            auto detector = auto_aim::make_detector(config);
            const auto result = detector->detect(cv::Mat(100, 100, CV_8UC3, cv::Scalar::all(0)));
            ASSERT_EQ(result.size(), 1U);
            for (std::size_t point = 0; point < result[0].corners.size(); ++point)
                EXPECT_EQ(result[0].corners[point],
                          cv::Point2f(corners[point * 2], corners[point * 2 + 1]));
        }
    }

    TEST_F(DetectorTest, LoadsSeparateModelConfigWithoutLosingRuntimeSettings) {
        std::filesystem::create_directory(directory / "profiles");
        std::ofstream model_yaml(directory / "profiles/model.yaml");
        model_yaml << "model_path: ../model.xml\nclasses:\n"
                "  - {label: one, type: small, color: blue}\n"
                "output:\n  layout: channels_first\n  class_offset: 4\n";
        model_yaml.close();
        std::ofstream runtime_yaml(directory / "runtime.yaml");
        runtime_yaml << "model_config: profiles/model.yaml\n"
                "device: CPU\nconfidence_threshold: 0.6\n";
        runtime_yaml.close();
        const auto loaded = auto_aim::load_detector_config((directory / "runtime.yaml").string());
        EXPECT_EQ(loaded.model_path, config.model_path);
        EXPECT_EQ(loaded.device, "CPU");
        EXPECT_FLOAT_EQ(loaded.confidence_threshold, .6F);
        EXPECT_TRUE(loaded.output.channels_first);
        EXPECT_EQ(loaded.classes[0].color, "blue");
    }
} // namespace
