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

    // 灯条二次矫正参数 取值参考 sp_vision 的传统方法配置
    struct CornerRefinerConfig {
        // 关闭时角点直接使用网络输出
        bool enabled = false;
        // 三通道取最大值后做二值化 灯条为高亮区域
        int threshold = 150;
        // 灯条长短边比和最短长度 单位为像素
        double min_lightbar_ratio = 1.5;
        double max_lightbar_ratio = 20;
        double min_lightbar_length = 8;
        // 灯条长轴与图像竖直方向的最大夹角 单位为弧度
        double max_angle_error_rad = 45.0 * 3.14159265358979323846 / 180.0;
        // 左右灯条中心到装甲板左右边中点的最大距离 按装甲板宽度归一化
        double max_center_offset_ratio = 0.5;
        // 两条灯条长度之比的上限和左右连线与顶边的最大夹角
        double max_side_ratio = 2.0;
        double max_roll_error_rad = 25.0 * 3.14159265358979323846 / 180.0;
    };

    struct DetectorConfig {
        std::string model_path;
        std::string device = "GPU";
        bool input_rgb = true;
        float input_scale = 1.0F / 255.0F;
        int padding_value = 0;
        bool center_padding = false;
        OutputLayout output;
        float confidence_threshold = 0.8F;
        float nms_threshold = 0.3F;
        // 网络角点送入 PnP 前用灯条图像信息修正
        CornerRefinerConfig corner_refine;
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
} // namespace auto_aim
