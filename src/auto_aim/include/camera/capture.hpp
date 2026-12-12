#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "camera/camera.hpp"

namespace auto_aim {
    enum class CaptureEventType { idle, connected, frame, timeout, disconnected };

    template<typename Frame>
    struct CaptureEvent {
        CaptureEventType type = CaptureEventType::idle;
        std::shared_ptr<Frame> frame;
        std::uint64_t connection_id = 0;
        std::string error;
    };

    // 调用方在采集线程反复 poll，返回的帧共享缓冲区直到所有持有者释放
    template<typename Frame, std::size_t PoolSize>
    class CameraCapture {
    public:
        CameraCapture(Camera &camera, std::chrono::milliseconds read_timeout,
                      std::chrono::milliseconds frame_timeout,
                      std::chrono::milliseconds reconnect_period)
            : camera_(camera), read_timeout_(read_timeout), frame_timeout_(frame_timeout),
              reconnect_period_(reconnect_period) {
            static_assert(PoolSize > 0);
            for (auto &frame: frames_) frame = std::make_shared<Frame>();
        }

        ~CameraCapture() {
            camera_.close();
        }

        CaptureEvent<Frame> poll() {
            const auto now = std::chrono::steady_clock::now();
            if (!connected_) {
                if (now < next_open_) return {};
                try {
                    camera_.open();
                    connected_ = true;
                    last_frame_ = std::chrono::steady_clock::now();
                    return {CaptureEventType::connected, {}, ++connection_id_, {}};
                } catch (const std::exception &error) {
                    return disconnect(error.what());
                }
            }
            const auto free = std::find_if(frames_.begin(), frames_.end(), [](const auto &frame) {
                return frame.use_count() == 1;
            });
            if (free == frames_.end()) return {};
            try {
                auto frame = *free;
                const auto captured = camera_.read(frame->storage, read_timeout_);
                if (!captured) {
                    if (std::chrono::steady_clock::now() - last_frame_ >= frame_timeout_)
                        return disconnect("相机取流超时，正在重新连接");
                    return {CaptureEventType::timeout, {}, connection_id_, {}};
                }
                last_frame_ = captured->received_at;
                frame->camera = *captured;
                return {CaptureEventType::frame, std::move(frame), connection_id_, {}};
            } catch (const std::exception &error) {
                return disconnect(error.what());
            }
        }

    private:
        CaptureEvent<Frame> disconnect(std::string error) {
            camera_.close();
            connected_ = false;
            next_open_ = std::chrono::steady_clock::now() + reconnect_period_;
            return {CaptureEventType::disconnected, {}, connection_id_, std::move(error)};
        }

        Camera &camera_;
        std::chrono::milliseconds read_timeout_, frame_timeout_, reconnect_period_;
        std::array<std::shared_ptr<Frame>, PoolSize> frames_;
        std::chrono::steady_clock::time_point last_frame_{}, next_open_{};
        std::uint64_t connection_id_ = 0;
        bool connected_ = false;
    };
} // namespace auto_aim
