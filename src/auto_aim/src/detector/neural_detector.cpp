#include "detector/neural_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <openvino/core/preprocess/pre_post_process.hpp>

#include "detector/corner_refiner.hpp"

namespace auto_aim {
    NeuralDetector::NeuralDetector(DetectorConfig config) : config_(std::move(config)) {
        if (!(config_.confidence_threshold > 0 && config_.confidence_threshold < 1) ||
            !(config_.nms_threshold > 0 && config_.nms_threshold <= 1) ||
            !std::isfinite(config_.input_scale) || config_.input_scale <= 0 ||
            config_.padding_value < 0 || config_.padding_value > 255 || config_.classes.empty() ||
            (config_.output.color_offset >= 0 && config_.colors.empty()))
            throw std::invalid_argument("Invalid detector thresholds or empty class mappings");

        const auto &layout = config_.output;
        if (layout.keypoint_offset < 0 || layout.class_offset < 0 || layout.color_offset < -1 ||
            layout.score_offset < -1)
            throw std::invalid_argument("Invalid output field offsets");
        std::array < bool, 4 > seen{};
        for (const int index: layout.keypoint_order) {
            if (index < 0 || index >= 4 || seen[index])
                throw std::invalid_argument("keypoint_order must be a permutation of 0,1,2,3");
            seen[index] = true;
        }

        auto network = core_.read_model(config_.model_path);
        if (network->inputs().size() != 1 || network->outputs().size() != 1 ||
            network->input().get_partial_shape().is_dynamic() ||
            network->output().get_partial_shape().is_dynamic())
            throw std::invalid_argument("Detector requires one static input and one static output");
        const auto input_shape = network->input().get_shape();
        const auto output_shape = network->output().get_shape();
        const std::size_t expected_columns = std::max(
            {
                static_cast<std::size_t>(layout.keypoint_offset) + 8,
                static_cast<std::size_t>(layout.class_offset) + config_.classes.size(),
                layout.color_offset < 0
                    ? 0
                    : static_cast<std::size_t>(layout.color_offset) + config_.colors.size(),
                layout.score_offset < 0 ? 0 : static_cast<std::size_t>(layout.score_offset) + 1
            });
        const std::array<std::pair<std::size_t, std::size_t>, 4> fields{
            {
                {static_cast<std::size_t>(layout.keypoint_offset), 8},
                {static_cast<std::size_t>(layout.class_offset), config_.classes.size()},
                {
                    layout.color_offset < 0 ? 0 : static_cast<std::size_t>(layout.color_offset),
                    layout.color_offset < 0 ? 0 : config_.colors.size()
                },
                {
                    layout.score_offset < 0 ? 0 : static_cast<std::size_t>(layout.score_offset),
                    layout.score_offset < 0 ? 0U : 1U
                }
            }
        };
        for (std::size_t i = 0; i < fields.size(); ++i) {
            for (std::size_t j = i + 1; j < fields.size(); ++j) {
                if (fields[i].second && fields[j].second &&
                    fields[i].first < fields[j].first + fields[j].second &&
                    fields[j].first < fields[i].first + fields[i].second)
                    throw std::invalid_argument("Output fields overlap in the model configuration");
            }
        }
        if (input_shape.size() != 4 || input_shape[0] != 1 || input_shape[1] != 3 ||
            input_shape[2] == 0 || input_shape[3] == 0 ||
            input_shape[2] > std::numeric_limits<int>::max() ||
            input_shape[3] > std::numeric_limits<int>::max() || output_shape.size() != 3 ||
            output_shape[0] != 1 || output_shape[1] == 0 || output_shape[2] == 0 ||
            output_shape[layout.channels_first ? 1 : 2] != expected_columns ||
            output_shape[1] > std::numeric_limits<int>::max() ||
            output_shape[2] > std::numeric_limits<int>::max())
            throw std::invalid_argument(
                "Model shapes do not match the configured input/output layout");
        input_size_ = {static_cast<int>(input_shape[3]), static_cast<int>(input_shape[2])};

        ov::preprocess::PrePostProcessor preprocessing(network);
        preprocessing.input()
                .tensor()
                .set_element_type(ov::element::u8)
                .set_layout("NHWC")
                .set_color_format(ov::preprocess::ColorFormat::BGR)
                .set_shape({1, input_size_.height, input_size_.width, 3});
        preprocessing.input().model().set_layout("NCHW");
        auto &steps = preprocessing.input().preprocess();
        steps.convert_element_type(ov::element::f32);
        if (config_.input_rgb) steps.convert_color(ov::preprocess::ColorFormat::RGB);
        steps.scale(1.0F / config_.input_scale);
        preprocessing.output().tensor().set_element_type(ov::element::f32);
        model_ =
                core_.compile_model(preprocessing.build(), config_.device,
                                    ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
        request_ = model_.create_infer_request();
        input_ = request_.get_input_tensor();
        resized_ = cv::Mat(input_size_, CV_8UC3, input_.data<std::uint8_t>());
    }

    std::vector<ArmorDetection> NeuralDetector::detect(const cv::Mat &image) {
        if (image.empty() || image.type() != CV_8UC3)
            throw std::invalid_argument("Detector input must be a nonempty BGR8 image");
        const double scale = std::min(static_cast<double>(input_size_.width) / image.cols,
                                      static_cast<double>(input_size_.height) / image.rows);
        const int width = std::max(1, static_cast<int>(image.cols * scale));
        const int height = std::max(1, static_cast<int>(image.rows * scale));
        const int pad_x = config_.center_padding ? (input_size_.width - width) / 2 : 0;
        const int pad_y = config_.center_padding ? (input_size_.height - height) / 2 : 0;
        // 缩放、补边位置和补边像素值由模型配置决定
        resized_.setTo(cv::Scalar::all(config_.padding_value));
        cv::resize(image, resized_(cv::Rect(pad_x, pad_y, width, height)), {width, height});
        request_.infer();
        auto detections = decode_output(request_.get_output_tensor(),
                                        static_cast<double>(width) / image.cols,
                                        static_cast<double>(height) / image.rows, pad_x, pad_y);
        // 网络给出的角点偏差几像素就会让斜视姿态明显波动 先按灯条图像二次精修
        refine_detections(image, detections, config_.corner_refine);
        return detections;
    }

    std::vector<ArmorDetection> NeuralDetector::decode_output(ov::Tensor output, double scale_x,
                                                              double scale_y, int pad_x,
                                                              int pad_y) {
        const auto shape = output.get_shape();
        const auto &layout = config_.output;
        cv::Mat predictions(static_cast<int>(shape[1]), static_cast<int>(shape[2]), CV_32F,
                            output.data<float>());
        if (layout.channels_first) {
            cv::transpose(predictions, output_rows_);
            predictions = output_rows_;
        }
        const float raw_threshold =
                layout.score_sigmoid
                    ? std::log(config_.confidence_threshold / (1 - config_.confidence_threshold))
                    : config_.confidence_threshold;
        std::vector<ArmorDetection> candidates;
        std::vector<cv::Rect2d> boxes;
        std::vector<float> scores;
        for (int row = 0; row < predictions.rows; ++row) {
            const auto *prediction = predictions.ptr<float>(row);
            if (layout.score_offset >= 0 && (!std::isfinite(prediction[layout.score_offset]) ||
                                             prediction[layout.score_offset] < raw_threshold))
                continue;
            const auto *class_scores = prediction + layout.class_offset;
            const auto *best_class =
                    std::max_element(class_scores, class_scores + config_.classes.size());
            const float score =
                    layout.score_offset < 0 ? *best_class : prediction[layout.score_offset];
            if (!std::isfinite(score) || score < raw_threshold) continue;
            if (!std::all_of(prediction, prediction + predictions.cols,
                             [](float value) { return std::isfinite(value); }))
                continue;
            const auto &armor_class = config_.classes[best_class - class_scores];
            if (!armor_class.enabled) continue;
            ArmorDetection detection;
            detection.color = armor_class.color;
            if (layout.color_offset >= 0) {
                const auto *colors = prediction + layout.color_offset;
                detection.color =
                        config_
                        .colors[std::max_element(colors, colors + config_.colors.size()) - colors];
            }
            detection.label = armor_class.label;
            detection.type = armor_class.type;
            detection.confidence = layout.score_sigmoid ? 1.0F / (1.0F + std::exp(-score)) : score;
            double left = std::numeric_limits<double>::max();
            double top = left;
            double right = std::numeric_limits<double>::lowest();
            double bottom = right;
            for (std::size_t point = 0; point < layout.keypoint_order.size(); ++point) {
                auto &corner = detection.corners[point];
                const int field = layout.keypoint_offset + layout.keypoint_order[point] * 2;
                corner = {
                    static_cast<float>((prediction[field] - pad_x) / scale_x),
                    static_cast<float>((prediction[field + 1] - pad_y) / scale_y)
                };
                left = std::min(left, static_cast<double>(corner.x));
                top = std::min(top, static_cast<double>(corner.y));
                right = std::max(right, static_cast<double>(corner.x));
                bottom = std::max(bottom, static_cast<double>(corner.y));
            }
            // 按模型角点顺序检查四边形，过滤共线、重复点、自交和凹四边形
            const cv::Mat contour(4, 1, CV_32FC2, detection.corners.data());
            const double area = cv::contourArea(contour);
            if (!std::isfinite(area) || area <= 0 || !cv::isContourConvex(contour)) continue;
            boxes.emplace_back(left, top, right - left, bottom - top);
            scores.push_back(detection.confidence);
            candidates.push_back(std::move(detection));
        }
        // 同一装甲板可能出现不同类别的重复预测，统一按空间重叠进行抑制
        std::vector<int> kept;
        cv::dnn::NMSBoxes(boxes, scores, config_.confidence_threshold, config_.nms_threshold, kept);
        std::vector<ArmorDetection> result;
        result.reserve(kept.size());
        for (const int index: kept) result.push_back(std::move(candidates[index]));
        return result;
    }
} // namespace auto_aim
