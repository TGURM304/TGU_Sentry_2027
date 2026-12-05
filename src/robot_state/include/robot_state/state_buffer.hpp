#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace robot_state {
    using SteadyClock = std::chrono::steady_clock;

    struct QuaternionState {
        std::array<double, 4> value{}; // w, x, y, z
        bool valid = false;
    };

    struct Vector3State {
        std::array<double, 3> value{};
        bool valid = false;
    };

    // 仅包含 MCU 本地可观测量，不依赖地图或定位
    struct LocalState {
        std::int64_t stamp_ns{};
        SteadyClock::time_point received_at{};
        std::string frame_id;
        QuaternionState orientation;
        Vector3State angular_velocity;
        Vector3State linear_acceleration;

        bool valid() const { return angular_velocity.valid || linear_acceleration.valid || orientation.valid; }
    };

    // 本地关节反馈独立采样，与 IMU 分开维护时间戳和历史
    struct JointState {
        std::int64_t stamp_ns{};
        SteadyClock::time_point received_at{};
        std::vector<std::string> name;
        std::vector<double> position;
        std::vector<double> velocity;
        std::vector<double> effort;

        bool valid() const { return !name.empty() && name.size() == position.size(); }
    };

    // 为后续 LIO 输入预留独立状态域，各物理量单独标记有效性
    struct LocalizationState {
        std::int64_t stamp_ns{};
        SteadyClock::time_point received_at{};
        std::string frame_id;
        Vector3State position;
        QuaternionState orientation;
        Vector3State linear_velocity;
        Vector3State angular_velocity;
        bool healthy = false;

        bool valid() const {
            return healthy && (position.valid || orientation.valid ||
                               linear_velocity.valid || angular_velocity.valid);
        }
    };

    enum class InsertResult { accepted, invalid_stamp, duplicate, out_of_order };

    enum class LookupStatus { missing, valid, invalid, expired };

    template<typename State>
    struct LatestState {
        LookupStatus status{LookupStatus::missing};
        std::optional<State> value;
    };

    // 每个实例独立维护一种状态域，接收时间负责过期，消息时间负责排序
    template<typename State>
    class StateBuffer {
    public:
        StateBuffer(std::size_t capacity, std::chrono::milliseconds retention)
            : capacity_(capacity), retention_(retention) {
            if (capacity == 0 || retention.count() <= 0)
                throw std::invalid_argument("history capacity and retention must be positive");
        }

        InsertResult insert(State state) {
            if (state.stamp_ns <= 0 || state.received_at == SteadyClock::time_point{})
                return InsertResult::invalid_stamp;
            std::lock_guard guard(mutex_);
            prune(state.received_at);
            if (!samples_.empty()) {
                if (state.stamp_ns == samples_.back().stamp_ns) return InsertResult::duplicate;
                if (state.stamp_ns < samples_.back().stamp_ns) return InsertResult::out_of_order;
                if (state.received_at < samples_.back().received_at) return InsertResult::out_of_order;
            }
            samples_.push_back(std::move(state));
            had_sample_ = true;
            while (samples_.size() > capacity_) samples_.pop_front();
            return InsertResult::accepted;
        }

        LatestState<State> latest(SteadyClock::time_point now, std::chrono::milliseconds timeout) {
            std::lock_guard guard(mutex_);
            prune(now);
            if (samples_.empty())
                return {had_sample_ ? LookupStatus::expired : LookupStatus::missing, std::nullopt};
            if (now - samples_.back().received_at >= timeout)
                return {LookupStatus::expired, std::nullopt};
            if (!samples_.back().valid())
                return {LookupStatus::invalid, std::nullopt};
            return {LookupStatus::valid, samples_.back()};
        }

        std::vector<State> range(std::int64_t from_ns, std::int64_t to_ns,
                                 SteadyClock::time_point now) {
            std::lock_guard guard(mutex_);
            prune(now);
            std::vector<State> result;
            if (from_ns > to_ns) return result;
            for (const auto &sample: samples_)
                if (sample.stamp_ns >= from_ns && sample.stamp_ns <= to_ns)
                    result.push_back(sample);
            return result;
        }

        std::size_t size(SteadyClock::time_point now) {
            std::lock_guard guard(mutex_);
            prune(now);
            return samples_.size();
        }

        void clear() {
            std::lock_guard guard(mutex_);
            samples_.clear();
            had_sample_ = false;
        }

    private:
        void prune(SteadyClock::time_point now) {
            while (!samples_.empty() && now - samples_.front().received_at >= retention_)
                samples_.pop_front();
        }

        const std::size_t capacity_;
        const std::chrono::milliseconds retention_;
        std::deque<State> samples_;
        bool had_sample_ = false;
        std::mutex mutex_;
    };
}
