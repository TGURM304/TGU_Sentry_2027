#pragma once

#include <algorithm>
#include <cmath>
#include <chrono>
#include <utility>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interfaces/msg/lio_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

namespace zlio::ros {
    // 直接接收前端数据，结合后端状态校验大 Yaw 位姿，不改变时间戳或发布 TF
    class Localization {
        using Odom = nav_msgs::msg::Odometry;
        using Pose = geometry_msgs::msg::PoseStamped;
        using Status = interfaces::msg::LioStatus;
        using Flag = std_msgs::msg::Bool;
        using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
        using Ms = std::chrono::milliseconds;
        static constexpr Ms future_tolerance{25};

        using SteadyClock = std::chrono::steady_clock;

        // 仅保留最后一帧有效数据的时间信息，用于拒绝重复、乱序和过期数据
        struct Sample {
            std_msgs::msg::Header header{};
            SteadyClock::time_point received{};
        };

    public:
        Localization(rclcpp::Node &node, std::string base, Ms timeout)
            : node_(node), timeout_(timeout), base_(std::move(base)) {
            odom_pub_ = node_.create_publisher<Odom>("~/localization/odometry", 5);
            pose_pub_ = node_.create_publisher<Pose>("~/localization/pose", 5);
            status_pub_ = node_.create_publisher<Status>("~/localization/status", 1);
            valid_pub_ = node_.create_publisher<Flag>("~/localization/valid", 1);
            diagnostics_ = node_.create_publisher<Diagnostics>("~/localization/diagnostics", 1);
            status_sub_ = node_.create_subscription<Status>(
                "~/status", 1, [this](const Status &m) {
                    if (!fresh(m.header, map_, &status_time_) ||
                        rclcpp::Time(m.header.stamp) <= rclcpp::Time(status_.header.stamp))
                        return;
                    const bool was_valid = status_.global_valid;
                    status_ = m;
                    status_at_ = SteadyClock::now();
                    if (!backend_ready()) {
                        pose_ = {};
                        if (was_valid) report();
                    }
                });
            pose_sub_ = node_.create_subscription<Pose>("~/base_pose", 5, [this](const Pose &m) {
                if (!frontend_ready() || !backend_ready() || !current(odometry_, odom_) ||
                    !fresh(m.header, map_, &pose_time_) || !valid_pose(m.pose)) return;
                if (store(pose_, m.header)) pose_pub_->publish(m);
            });
        }

        void updateFrontend(bool valid) {
            const bool lost = !valid && lio_valid_;
            heartbeat_ = SteadyClock::now();
            lio_valid_ = valid;
            if (lost) {
                odometry_ = pose_ = {};
                odom_time_.received = pose_time_.received = {};
            }
            report();
        }

        void updateOdometry(const Odom &m) {
            if (!frontend_ready() || !fresh(m.header, odom_, &odom_time_) || m.child_frame_id != base_ ||
                !valid_pose(m.pose.pose) || !finite(m.twist.twist.linear) || !finite(m.twist.twist.angular) ||
                !covariance(m.pose.covariance) || !covariance(m.twist.covariance)) return;
            if (store(odometry_, m.header)) odom_pub_->publish(m);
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

        // 仅在收包时记录偏差，检查历史数据不能刷新接收时间
        struct Timing {
            const char *name;
            SteadyClock::time_point received{};
            std::chrono::nanoseconds age{};
        };

        bool fresh(const std_msgs::msg::Header &header, const std::string &frame, Timing *input = nullptr) const {
            if (header.frame_id != frame || header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000)
                return false;
            const auto stamp = rclcpp::Time(header.stamp).nanoseconds();
            const auto age = std::chrono::nanoseconds(node_.now().nanoseconds() - stamp);
            const bool valid = stamp > 0 && age >= -future_tolerance && age < timeout_;
            if (input) {
                input->received = SteadyClock::now();
                input->age = age;
                if (!valid)
                    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 3000,
                        "拒收%s，时间戳%s %.2f ms", input->name, age.count() < 0 ? "超前" : "过期",
                        std::abs(age.count() * 1e-6));
            }
            return valid;
        }

        std::string reason(const Timing &input) const {
            const std::string name = input.name;
            if (input.received == SteadyClock::time_point{}) return "尚未收到" + name;
            const auto gap = SteadyClock::now() - input.received;
            if (gap >= timeout_)
                return name + "断流 " + std::to_string(std::chrono::duration_cast<Ms>(gap).count()) + " ms";
            const auto age = std::chrono::duration_cast<Ms>(input.age).count();
            if (input.age < -future_tolerance) return name + "时间戳超前 " + std::to_string(-age) + " ms";
            if (input.age >= timeout_) return name + "到达时已过期，帧龄 " + std::to_string(age) + " ms";
            return name + "无有效新帧";
        }

        static bool store(Sample &sample, const std_msgs::msg::Header &header) {
            if (rclcpp::Time(header.stamp) <= rclcpp::Time(sample.header.stamp)) return false;
            sample = {header, SteadyClock::now()};
            return true;
        }

        bool current(const Sample &sample, const std::string &frame) const {
            return SteadyClock::now() - sample.received < timeout_ && fresh(sample.header, frame);
        }

        bool frontend_ready() const { return lio_valid_ && SteadyClock::now() - heartbeat_ < timeout_; }

        bool backend_ready() const {
            return status_.state == Status::MAPPING && status_.global_valid && status_.odometry_valid &&
                   SteadyClock::now() - status_at_ < timeout_ && fresh(status_.header, map_);
        }

        void report() {
            Status out = status_;
            out.header.frame_id = map_;
            out.header.stamp = node_.now();
            out.odometry_valid = frontend_ready() && current(odometry_, odom_);
            out.global_valid = out.odometry_valid && backend_ready() && current(pose_, map_);
            if (!out.global_valid) {
                const bool stale = SteadyClock::now() - status_at_ >= timeout_ || !fresh(status_.header, map_);
                if (stale || out.state == Status::MAPPING) {
                    out.state = out.odometry_valid ? Status::DEGRADED : Status::INVALID;
                    if (SteadyClock::now() - heartbeat_ >= timeout_) out.reason = "LIO 有效性心跳断流";
                    else if (!lio_valid_) out.reason = "LIO 前端报告无效";
                    else if (!out.odometry_valid) out.reason = reason(odom_time_);
                    else out.reason = reason(stale ? status_time_ : pose_time_);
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
        const std::string base_, odom_ = "odom", map_ = "map";
        Sample odometry_, pose_;
        SteadyClock::time_point heartbeat_{}, status_at_{};
        Timing odom_time_{"里程计"}, pose_time_{"全局位姿"}, status_time_{"后端状态"};
        Status status_;
        bool lio_valid_ = false, was_valid_ = false;
        rclcpp::Subscription<Status>::SharedPtr status_sub_;
        rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
        rclcpp::Publisher<Flag>::SharedPtr valid_pub_;
        rclcpp::Publisher<Status>::SharedPtr status_pub_;
        rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
        rclcpp::Publisher<Pose>::SharedPtr pose_pub_;
        rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics_;
    };
} // namespace zlio::ros
