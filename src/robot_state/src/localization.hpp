#pragma once

#include <algorithm>
#include <cmath>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interfaces/msg/lio_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "robot_state/state_buffer.hpp"

namespace robot_state {
    // 独立 LIO 模式只消费大 Yaw 输出，不改变原始时间戳或发布 TF
    class Localization {
        using Odom = nav_msgs::msg::Odometry;
        using Pose = geometry_msgs::msg::PoseStamped;
        using Status = interfaces::msg::LioStatus;
        using Flag = std_msgs::msg::Bool;
        using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
        using Ms = std::chrono::milliseconds;

        template<class T>
        struct Sample {
            std::int64_t stamp_ns;
            SteadyClock::time_point received_at;
            typename T::ConstSharedPtr message;
            bool valid() const { return bool(message); }
        };

        template<class T>
        using History = StateBuffer<Sample<T>>;

        template<class T>
        T param(const char *name, T fallback) {
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            return node_.declare_parameter<T>(name, fallback, descriptor);
        }

    public:
        explicit Localization(rclcpp::Node &node) : node_(node) {
            const int capacity = param("history_capacity", 256);
            const Ms retention(param("history_retention_ms", 5000));
            const Ms period(param("status_period_ms", 50));
            timeout_ = Ms(param("localization_timeout_ms", 500));
            base_ = param<std::string>("base_frame_id", "base_link");
            odom_ = param<std::string>("odom_frame_id", "odom");
            map_ = param<std::string>("map_frame_id", "map");
            if (capacity <= 0 || period.count() <= 0 || period >= timeout_ || retention < timeout_ ||
                base_.empty() || odom_.empty() || map_.empty() || base_ == odom_ ||
                base_ == map_ || odom_ == map_ || param("publish_tf", false))
                throw std::invalid_argument("Invalid standalone localization settings");
            odometry_ = std::make_unique<History<Odom>>(capacity, retention);
            poses_ = std::make_unique<History<Pose>>(capacity, retention);
            odom_pub_ = node_.create_publisher<Odom>("~/odometry", 5);
            pose_pub_ = node_.create_publisher<Pose>("~/pose", 5);
            status_pub_ = node_.create_publisher<Status>("~/localization_status", 1);
            valid_pub_ = node_.create_publisher<Flag>("~/localization_valid", 1);
            diagnostics_ = node_.create_publisher<Diagnostics>("~/status", 1);
            valid_sub_ = node_.create_subscription<Flag>(
                param<std::string>("lio_valid_topic", "/lio/valid"), 1, [this](const Flag &m) {
                    const bool lost = !m.data && heartbeat_ != SteadyClock::time_point{};
                    heartbeat_ = m.data ? SteadyClock::now() : SteadyClock::time_point{};
                    if (lost) {
                        odometry_->clear();
                        poses_->clear();
                        report();
                    }
                });
            status_sub_ = node_.create_subscription<Status>(
                param<std::string>("lio_status_topic", "/lio/status"), 1, [this](const Status &m) {
                    if (!fresh(m.header, map_) || rclcpp::Time(m.header.stamp) <= rclcpp::Time(status_.header.stamp))
                        return;
                    const bool was_valid = status_.global_valid;
                    status_ = m;
                    status_at_ = SteadyClock::now();
                    if (!backend_ready()) {
                        poses_->clear();
                        if (was_valid) report();
                    }
                });
            odom_sub_ = node_.create_subscription<Odom>(
                param<std::string>("odometry_topic", "/lio/base_odometry"), 5,
                [this](Odom::ConstSharedPtr m) {
                    if (!frontend_ready() || !fresh(m->header, odom_) || m->child_frame_id != base_ ||
                        !valid_pose(m->pose.pose) || !finite(m->twist.twist.linear) ||
                        !finite(m->twist.twist.angular) || !covariance(m->pose.covariance) ||
                        !covariance(m->twist.covariance)) return;
                    if (store(*odometry_, m)) odom_pub_->publish(*m);
                });
            pose_sub_ = node_.create_subscription<Pose>(
                param<std::string>("pose_topic", "/lio/base_pose"), 5,
                [this](Pose::ConstSharedPtr m) {
                    if (!frontend_ready() || !backend_ready() || !current(*odometry_, odom_) ||
                        !fresh(m->header, map_) || !valid_pose(m->pose)) return;
                    if (store(*poses_, m)) pose_pub_->publish(*m);
                });
            timer_ = node_.create_wall_timer(period, [this] { report(); });
        }

    private:
        static bool finite(const auto &v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }

        static bool valid_pose(const geometry_msgs::msg::Pose &p) {
            const auto &q = p.orientation;
            return finite(p.position) && std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) < .002;
        }

        static bool covariance(const std::array<double, 36> &c) {
            for (int i = 0; i < 36; i += 7)
                if (c[i] < 0) return false;
            return std::all_of(c.begin(), c.end(), [](double v) { return std::isfinite(v); });
        }

        bool fresh(const std_msgs::msg::Header &header, const std::string &frame) const {
            if (header.frame_id != frame || header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000)
                return false;
            const auto stamp = rclcpp::Time(header.stamp).nanoseconds();
            const auto age = std::chrono::nanoseconds(node_.now().nanoseconds() - stamp);
            return stamp > 0 && age.count() >= 0 && age < timeout_;
        }

        template<class T>
        static bool store(History<T> &history, const typename T::ConstSharedPtr &m) {
            return history.insert({rclcpp::Time(m->header.stamp).nanoseconds(), SteadyClock::now(), m})
                == InsertResult::accepted;
        }

        template<class T>
        bool current(History<T> &history, const std::string &frame) const {
            const auto last = history.latest(SteadyClock::now(), timeout_);
            return last.status == LookupStatus::valid && fresh(last.value->message->header, frame);
        }

        bool frontend_ready() const { return SteadyClock::now() - heartbeat_ < timeout_; }

        bool backend_ready() const {
            return status_.state == Status::MAPPING && status_.global_valid && status_.odometry_valid &&
                   SteadyClock::now() - status_at_ < timeout_ && fresh(status_.header, map_);
        }

        void report() {
            Status out = status_;
            out.header.frame_id = map_;
            out.header.stamp = node_.now();
            out.odometry_valid = frontend_ready() && current(*odometry_, odom_);
            out.global_valid = out.odometry_valid && backend_ready() && current(*poses_, map_);
            if (!out.global_valid) {
                const bool stale = SteadyClock::now() - status_at_ >= timeout_ || !fresh(status_.header, map_);
                if (stale || out.state == Status::MAPPING) {
                    out.state = out.odometry_valid ? Status::DEGRADED : Status::INVALID;
                    if (!out.odometry_valid) out.reason = "里程计不可用或超时";
                    else out.reason = stale ? "后端状态不可用或超时" : "全局位姿不可用或超时";
                }
            }
            Flag valid;
            valid.data = out.global_valid;
            if (was_valid_ && !valid.data)
                RCLCPP_WARN(node_.get_logger(), "定位失效：%s，后端待处理帧 %u",
                            out.reason.c_str(), static_cast<unsigned>(out.pending_frames));
            was_valid_ = valid.data;
            valid_pub_->publish(valid);
            status_pub_->publish(out);
            Diagnostics diagnostics;
            diagnostics.header = out.header;
            auto &entry = diagnostics.status.emplace_back();
            entry.name = std::string(node_.get_fully_qualified_name()) + "/localization";
            entry.hardware_id = base_;
            entry.level = out.global_valid ? entry.OK : out.odometry_valid ? entry.WARN : entry.STALE;
            entry.message = out.global_valid ? "定位有效" : out.reason;
            diagnostics_->publish(diagnostics);
        }

        rclcpp::Node &node_;
        Ms timeout_{};
        std::string base_, odom_, map_;
        std::unique_ptr<History<Odom>> odometry_;
        std::unique_ptr<History<Pose>> poses_;
        SteadyClock::time_point heartbeat_{}, status_at_{};
        Status status_;
        bool was_valid_ = false;
        rclcpp::Subscription<Flag>::SharedPtr valid_sub_;
        rclcpp::Subscription<Status>::SharedPtr status_sub_;
        rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
        rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
        rclcpp::Publisher<Flag>::SharedPtr valid_pub_;
        rclcpp::Publisher<Status>::SharedPtr status_pub_;
        rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
        rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
        rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
        rclcpp::TimerBase::SharedPtr timer_;
    };
} // namespace robot_state
