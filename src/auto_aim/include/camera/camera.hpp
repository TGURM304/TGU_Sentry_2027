#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core/mat.hpp>

namespace auto_aim {
    struct CameraConfig {
        std::string serial_number; // 为空时仅允许连接一台 USB 相机。
        double exposure_us = 2000.0;
        double gain = 0.0;
        std::optional<double> frame_rate; // 未设置时沿用设备帧率配置。
        std::optional<unsigned int> bayer_conversion_quality; // 0 快速，1 均衡，2 最优，3 最优+。
    };

    struct CameraFrame {
        cv::Mat image; // BGR8 图像；使用外部缓冲区重载时为该缓冲区的视图。
        std::chrono::steady_clock::time_point received_at; // SDK 返回帧的本机时刻。
        std::uint64_t device_timestamp; // 原始设备计数，不视为 ROS 时间或纳秒。
        std::uint32_t sequence;
    };

    // 同一个实例的操作须由调用方串行执行。
    class Camera {
    public:
        explicit Camera(CameraConfig config = {});

        ~Camera();

        Camera(const Camera &) = delete;

        Camera &operator=(const Camera &) = delete;

        Camera(Camera &&) = delete;

        Camera &operator=(Camera &&) = delete;

        void open(); // 已打开时先关闭，也可用于断线后重连。
        void close() noexcept;

        bool is_connected() const;

        // 超时返回 nullopt，其他错误抛出异常。超时不会关闭相机。
        std::optional<CameraFrame> read(
            std::chrono::milliseconds timeout = std::chrono::milliseconds{100});

        // 返回图像借用 storage，使用期间不得修改、释放或重新分配 storage。
        // 同尺寸时复用容量，SDK 直接写入该缓冲区。
        std::optional<CameraFrame> read(
            std::vector<std::uint8_t>& storage,
            std::chrono::milliseconds timeout = std::chrono::milliseconds{100});

    private:
        std::optional<CameraFrame> read_frame(
            std::vector<std::uint8_t>* storage, std::chrono::milliseconds timeout);

        CameraConfig config_;
        void *handle_ = nullptr;
        bool sdk_acquired_ = false;
        bool opened_ = false;
        bool grabbing_ = false;
    };
} // namespace auto_aim
