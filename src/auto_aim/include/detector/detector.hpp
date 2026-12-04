#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace auto_aim {
    enum class ArmorType { unknown, small, big };

    struct ArmorDetection {
        // 原图像素坐标，依次为左上、右上、右下、左下，保留模型关键点的物理含义
        std::array<cv::Point2f, 4> corners;
        std::string color;
        std::string label;
        ArmorType type = ArmorType::unknown;
        float confidence = 0;
    };

    struct ArmorClass {
        std::string label;
        ArmorType type = ArmorType::unknown;
        bool enabled = true;
        std::string color = "unknown";
    };

    struct OutputLayout {
        // 支持 [1,N,F] 和 [1,F,N]，所有偏移均按一条候选的字段编号计算
        bool channels_first = false;
        int keypoint_offset = 0;
        std::array<int, 4> keypoint_order{0, 1, 2, 3};
        int class_offset = 0;
        // 负数表示颜色包含在联合类别映射中
        int color_offset = -1;
        // 负数表示使用最大类别分数作为置信度
        int score_offset = -1;
        bool score_sigmoid = false;
    };

    struct DetectorConfig {
        std::string backend = "neural";
        std::string model_path;
        std::string device = "GPU";
        bool input_rgb = true;
        float input_scale = 1.0F / 255.0F;
        int padding_value = 0;
        bool center_padding = false;
        OutputLayout output;
        float confidence_threshold = 0.8F;
        float nms_threshold = 0.3F;
        std::vector<std::string> colors;
        std::vector<ArmorClass> classes;
    };

    // 模型相对路径以配置文件所在目录为基准
    DetectorConfig load_detector_config(const std::string &path);

    // 同一个实例的调用须由调用方串行执行
    class Detector {
    public:
        virtual ~Detector() = default;

        virtual std::vector<ArmorDetection> detect(const cv::Mat &bgr_image) = 0;
    };

    std::unique_ptr<Detector> make_detector(const DetectorConfig &config);
}
