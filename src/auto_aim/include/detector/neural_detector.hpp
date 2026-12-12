#pragma once

#include "detector/detector.hpp"
#include <openvino/openvino.hpp>

namespace auto_aim {
    class NeuralDetector final : public Detector {
    public:
        explicit NeuralDetector(DetectorConfig config);

        NeuralDetector(const NeuralDetector &) = delete;

        NeuralDetector &operator=(const NeuralDetector &) = delete;

        std::vector<ArmorDetection> detect(const cv::Mat &bgr_image) override;

    private:
        std::vector<ArmorDetection> decode_output(ov::Tensor output, double scale_x, double scale_y,
                                                  int pad_x, int pad_y);

        DetectorConfig config_;
        ov::Core core_;
        ov::CompiledModel model_;
        ov::InferRequest request_;
        ov::Tensor input_;
        cv::Mat resized_;
        cv::Mat output_rows_;
        cv::Size input_size_;
    };
} // namespace auto_aim
