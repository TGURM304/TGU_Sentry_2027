#include "robot_state/state_buffer.hpp"
#include "robot_state/imu_transform.hpp"

#include <chrono>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <set>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace robot_state {
    using Milliseconds = std::chrono::milliseconds;
    using DiagnosticArray = diagnostic_msgs::msg::DiagnosticArray;
    using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
    using ImuMessage = sensor_msgs::msg::Imu;
    using JointMessage = sensor_msgs::msg::JointState;

    class RobotStateNode final : public rclcpp::Node {
    public:
        RobotStateNode() : Node("robot_state") {
            rcl_interfaces::msg::ParameterDescriptor startup_only;
            startup_only.read_only = true;
            const auto imu_topic = declare_parameter("imu_topic", std::string("/host_comm/imu"), startup_only);
            const auto host_status_topic = declare_parameter("host_status_topic", std::string("/host_comm/status"),
                                                             startup_only);
            const auto joint_topic = declare_parameter("joint_states_topic", std::string("/host_comm/joint_states"),
                                                       startup_only);
            imu_frame_id_ = declare_parameter("imu_frame_id", std::string("imu_link"), startup_only);
            imu_target_frame_id_ = declare_parameter("imu_target_frame_id", imu_frame_id_, startup_only);
            const auto rotation = declare_parameter("imu_rotation_matrix",
                                                    std::vector<double>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0},
                                                    startup_only);
            imu_transform_ = std::make_unique<ImuTransform>(rotation, imu_target_frame_id_);
            const auto capacity = declare_parameter<int>("history_capacity", 256, startup_only);
            const auto retention_ms = declare_parameter<int>("history_retention_ms", 5000, startup_only);
            const auto timeout_ms = declare_parameter<int>("imu_timeout_ms", 500, startup_only);
            const auto joint_timeout_ms = declare_parameter<int>("joint_timeout_ms", 500, startup_only);
            const auto localization_capacity = declare_parameter<int>("localization_history_capacity", 64,
                                                                      startup_only);
            const auto localization_retention_ms = declare_parameter<int>("localization_history_retention_ms", 5000,
                                                                          startup_only);
            const auto localization_timeout_ms = declare_parameter<int>("localization_timeout_ms", 1000,
                                                                        startup_only);
            const auto comm_timeout_ms = declare_parameter<int>("comm_timeout_ms", 1500, startup_only);
            const auto status_ms = declare_parameter<int>("status_period_ms", 500, startup_only);
            // 由统一 launch 读取此参数并控制机械 TF 发布节点
            declare_parameter("publish_tf", false, startup_only);
            if (imu_topic.empty() || host_status_topic.empty() || joint_topic.empty() || imu_frame_id_.empty() ||
                capacity <= 0 || retention_ms <= 0 || timeout_ms <= 0 ||
                retention_ms < timeout_ms || joint_timeout_ms <= 0 || retention_ms < joint_timeout_ms ||
                localization_capacity <= 0 ||
                localization_retention_ms < localization_timeout_ms || localization_timeout_ms <= 0 ||
                comm_timeout_ms <= 0 || status_ms <= 0)
                throw std::invalid_argument("Invalid robot_state topics, frames or periods");
            history_capacity_ = static_cast<std::size_t>(capacity);
            imu_timeout_ = Milliseconds{timeout_ms};
            joint_timeout_ = Milliseconds{joint_timeout_ms};
            localization_timeout_ = Milliseconds{localization_timeout_ms};
            comm_timeout_ = Milliseconds{comm_timeout_ms};
            history_ = std::make_unique<StateBuffer<LocalState> >(history_capacity_, Milliseconds{retention_ms});
            joint_history_ = std::make_unique<StateBuffer<JointState> >(history_capacity_, Milliseconds{retention_ms});
            localization_history_ = std::make_unique<StateBuffer<LocalizationState> >(
                static_cast<std::size_t>(localization_capacity), Milliseconds{localization_retention_ms});

            const auto qos = rclcpp::SensorDataQoS().keep_last(1);
            imu_subscription_ = create_subscription<ImuMessage>(imu_topic, qos,
                                                                [this](ImuMessage::ConstSharedPtr message) {
                                                                    receive_imu(*message);
                                                                });
            host_status_subscription_ = create_subscription<DiagnosticArray>(host_status_topic, 5,
                                                                             [this](
                                                                         DiagnosticArray::ConstSharedPtr message) {
                                                                                 receive_host_status(*message);
                                                                             });
            imu_publisher_ = create_publisher<ImuMessage>("~/imu", qos);
            joint_subscription_ = create_subscription<JointMessage>(joint_topic, qos,
                                                                    [this](JointMessage::ConstSharedPtr message) {
                                                                        receive_joints(*message);
                                                                    });
            joint_publisher_ = create_publisher<JointMessage>("/joint_states", qos);
            status_publisher_ = create_publisher<DiagnosticArray>("~/status", 5);
            status_timer_ = create_wall_timer(Milliseconds{status_ms}, [this] { publish_status(); });
        }

    private:
        static void add(DiagnosticStatus &status, const std::string &key, const std::string &value) {
            auto &item = status.values.emplace_back();
            item.key = key;
            item.value = value;
        }

        template<typename T>
        static void add_number(DiagnosticStatus &status, const std::string &key, T value) {
            add(status, key, std::to_string(value));
        }

        void invalid_imu(const std::string &reason) {
            ++invalid_count_;
            last_invalid_at_ = SteadyClock::now();
            last_invalid_reason_ = reason;
        }

        void receive_imu(const ImuMessage &message) {
            ++received_count_;
            last_receive_time_ns_ = now().nanoseconds();
            const auto received_at = SteadyClock::now();
            if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U) {
                invalid_imu("IMU timestamp invalid");
                return;
            }
            const auto stamp_ns = rclcpp::Time(message.header.stamp).nanoseconds();
            const auto age_ns = last_receive_time_ns_ - stamp_ns;
            if (message.header.frame_id != imu_frame_id_ || stamp_ns <= 0 || age_ns < 0 ||
                age_ns >= std::chrono::duration_cast<std::chrono::nanoseconds>(imu_timeout_).count()) {
                invalid_imu("IMU frame or timestamp invalid");
                return;
            }
            const auto &a = message.linear_acceleration;
            const auto &g = message.angular_velocity;
            const auto finite_vector = [](const auto &value) {
                return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
            };
            if (!finite_vector(a) || !finite_vector(g)) {
                invalid_imu("IMU acceleration or angular velocity invalid");
                return;
            }
            const bool orientation_available = message.orientation_covariance[0] != -1.0;
            const auto &q = message.orientation;
            if (orientation_available &&
                (!std::isfinite(q.w) || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
                 !std::isfinite(message.orientation_covariance[0]) ||
                 !(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z > 0.0))) {
                invalid_imu("IMU orientation invalid");
                return;
            }

            ImuMessage transformed;
            try {
                transformed = imu_transform_->apply(message);
            } catch (const std::invalid_argument &error) {
                invalid_imu(error.what());
                return;
            }
            const auto &target_q = transformed.orientation;
            const auto &target_g = transformed.angular_velocity;
            const auto &target_a = transformed.linear_acceleration;
            LocalState state;
            state.stamp_ns = stamp_ns;
            state.received_at = received_at;
            state.frame_id = transformed.header.frame_id;
            state.orientation = {{target_q.w, target_q.x, target_q.y, target_q.z}, orientation_available};
            state.angular_velocity = {
                {target_g.x, target_g.y, target_g.z},
                transformed.angular_velocity_covariance[0] != -1.0
            };
            state.linear_acceleration = {
                {target_a.x, target_a.y, target_a.z},
                transformed.linear_acceleration_covariance[0] != -1.0
            };
            switch (history_->insert(std::move(state))) {
                case InsertResult::accepted:
                    ++accepted_count_;
                    last_valid_at_ = received_at;
                    last_imu_stamp_ns_ = stamp_ns;
                    orientation_available_ = orientation_available;
                    imu_publisher_->publish(transformed);
                    return;
                case InsertResult::duplicate:
                    ++duplicate_count_;
                    invalid_imu("Duplicate IMU timestamp");
                    return;
                case InsertResult::out_of_order:
                    ++out_of_order_count_;
                    invalid_imu("IMU timestamp moved backwards");
                    return;
                case InsertResult::invalid_stamp:
                    invalid_imu("Invalid IMU timestamp");
                    return;
            }
        }

        void receive_joints(const JointMessage &message) {
            ++received_joints_;
            const auto received_at = SteadyClock::now();
            const auto stamp_ns = static_cast<std::int64_t>(message.header.stamp.sec) * 1000000000LL +
                                  message.header.stamp.nanosec;
            const auto age_ns = now().nanoseconds() - stamp_ns;
            const std::set<std::string> names(message.name.begin(), message.name.end());
            const auto finite = [](const auto &values) {
                return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
            };
            const auto count = message.name.size();
            if (message.header.stamp.sec < 0 || message.header.stamp.nanosec >= 1000000000U ||
                stamp_ns <= 0 || age_ns < 0 ||
                age_ns >= std::chrono::duration_cast<std::chrono::nanoseconds>(joint_timeout_).count() ||
                count == 0 || names.size() != count || names.contains("") || message.position.size() != count ||
                (!message.velocity.empty() && message.velocity.size() != count) ||
                (!message.effort.empty() && message.effort.size() != count) ||
                !finite(message.position) || !finite(message.velocity) || !finite(message.effort)) {
                ++invalid_joints_;
                last_invalid_joint_at_ = received_at;
                return;
            }
            JointState state;
            state.stamp_ns = stamp_ns;
            state.received_at = received_at;
            state.name = message.name;
            state.position = message.position;
            state.velocity = message.velocity;
            state.effort = message.effort;
            if (joint_history_->insert(std::move(state)) != InsertResult::accepted) {
                ++invalid_joints_;
                last_invalid_joint_at_ = received_at;
                return;
            }
            last_joint_at_ = received_at;
            last_joint_stamp_ns_ = stamp_ns;
            ++accepted_joints_;
            constexpr std::array joint_names{"chassis_joint", "small_yaw_joint", "pitch_joint"};
            for (std::size_t index = 0; index < message.name.size(); ++index)
                for (std::size_t joint = 0; joint < joint_names.size(); ++joint)
                    if (message.name[index] == joint_names[joint]) {
                        joint_at_[joint] = received_at;
                        joint_stamp_ns_[joint] = stamp_ns;
                        joint_position_rad_[joint] = message.position[index];
                    }
            joint_publisher_->publish(message);
        }

        void receive_host_status(const DiagnosticArray &message) {
            for (const auto &status: message.status) {
                if (!status.name.ends_with("/serial")) continue;
                bool connected = status.level != DiagnosticStatus::ERROR;
                for (const auto &value: status.values)
                    if (value.key == "connected") connected = value.value == "1";
                host_connected_ = connected;
                host_status_level_ = status.level;
                last_host_status_at_ = SteadyClock::now();
                return;
            }
        }

        void publish_status() {
            const auto sample_at = SteadyClock::now();
            DiagnosticArray message;
            message.header.stamp = now();
            auto &imu = message.status.emplace_back();
            imu.name = std::string(get_fully_qualified_name()) + "/imu";
            imu.hardware_id = imu_target_frame_id_;
            const auto current = history_->latest(sample_at, imu_timeout_);
            const bool recent_invalid = last_invalid_at_ != SteadyClock::time_point{} &&
                                        sample_at - last_invalid_at_ < imu_timeout_ && last_invalid_at_ >
                                        last_valid_at_;
            if (recent_invalid) {
                imu.level = DiagnosticStatus::ERROR;
                imu.message = last_invalid_reason_;
            } else if (current.status == LookupStatus::valid) {
                imu.level = DiagnosticStatus::OK;
                imu.message = "Receiving valid IMU";
            } else if (current.status == LookupStatus::expired) {
                imu.level = DiagnosticStatus::STALE;
                imu.message = "IMU timeout";
            } else if (current.status == LookupStatus::invalid) {
                imu.level = DiagnosticStatus::ERROR;
                imu.message = "IMU state invalid";
            } else {
                imu.level = DiagnosticStatus::WARN;
                imu.message = "Waiting for IMU";
            }
            const double elapsed = std::chrono::duration<double>(sample_at - frequency_sample_at_).count();
            const double frequency = elapsed > 0 ? (accepted_count_ - frequency_sample_count_) / elapsed : 0.0;
            frequency_sample_at_ = sample_at;
            frequency_sample_count_ = accepted_count_;
            add_number(imu, "receive_hz", frequency);
            add_number(imu, "received", received_count_);
            add_number(imu, "accepted", accepted_count_);
            add_number(imu, "invalid", invalid_count_);
            add_number(imu, "duplicate", duplicate_count_);
            add_number(imu, "out_of_order", out_of_order_count_);
            add_number(imu, "history_size", history_->size(sample_at));
            add_number(imu, "history_capacity", history_capacity_);
            add_number(imu, "last_receive_time_ns", last_receive_time_ns_);
            add_number(imu, "last_imu_stamp_ns", last_imu_stamp_ns_);
            add_number(imu, "age_ms", last_valid_at_ == SteadyClock::time_point{}
                                          ? -1
                                          : std::chrono::duration_cast<Milliseconds>(
                                              sample_at - last_valid_at_).count());
            add(imu, "timed_out", current.status == LookupStatus::expired ? "1" : "0");
            add(imu, "stamp_source", "host_receive_time");
            add(imu, "input_frame_id", imu_frame_id_);
            add(imu, "output_frame_id", imu_target_frame_id_);
            add(imu, "orientation_available", orientation_available_ ? "1" : "0");

            auto &joints = message.status.emplace_back();
            joints.name = std::string(get_fully_qualified_name()) + "/joints";
            const bool recent_invalid_joint = last_invalid_joint_at_ > last_joint_at_ &&
                                              sample_at - last_invalid_joint_at_ < joint_timeout_;
            const auto known = std::count_if(joint_at_.begin(), joint_at_.end(), [](auto sample) {
                return sample != SteadyClock::time_point{};
            });
            const auto fresh = std::count_if(joint_at_.begin(), joint_at_.end(), [this, sample_at](auto sample) {
                return sample != SteadyClock::time_point{} && sample_at - sample < joint_timeout_;
            });
            if (recent_invalid_joint) {
                joints.level = DiagnosticStatus::ERROR;
                joints.message = "Invalid joint feedback";
            } else if (fresh == static_cast<std::ptrdiff_t>(joint_at_.size())) {
                joints.level = DiagnosticStatus::OK;
                joints.message = "Receiving joint feedback";
            } else if (fresh > 0) {
                joints.level = DiagnosticStatus::WARN;
                joints.message = "Partial joint feedback";
            } else if (known > 0) {
                joints.level = DiagnosticStatus::STALE;
                joints.message = "Joint feedback timeout";
            } else {
                joints.level = DiagnosticStatus::WARN;
                joints.message = "Waiting for joint feedback";
            }
            add_number(joints, "received", received_joints_);
            add_number(joints, "accepted", accepted_joints_);
            add_number(joints, "invalid", invalid_joints_);
            add_number(joints, "history_size", joint_history_->size(sample_at));
            add_number(joints, "history_capacity", history_capacity_);
            add_number(joints, "last_joint_stamp_ns", last_joint_stamp_ns_);
            add_number(joints, "age_ms", last_joint_at_ == SteadyClock::time_point{}
                                             ? -1
                                             : std::chrono::duration_cast<Milliseconds>(sample_at - last_joint_at_).
                                             count());
            add(joints, "stamp_source", "host_receive_time");
            add(joints, "timed_out", known > 0 && fresh == 0 ? "1" : "0");
            constexpr std::array joint_names{"chassis_joint", "small_yaw_joint", "pitch_joint"};
            for (std::size_t index = 0; index < joint_names.size(); ++index) {
                const auto available = joint_at_[index] != SteadyClock::time_point{} &&
                                       sample_at - joint_at_[index] < joint_timeout_;
                const std::string prefix = std::string(joint_names[index]) + ".";
                add(joints, prefix + "available", available ? "1" : "0");
                add(joints, prefix + "position_rad", available ? std::to_string(joint_position_rad_[index]) : "N/A");
                add_number(joints, prefix + "last_stamp_ns", joint_stamp_ns_[index]);
                add_number(joints, prefix + "age_ms",
                           joint_at_[index] == SteadyClock::time_point{}
                               ? -1
                               : std::chrono::duration_cast<Milliseconds>(sample_at - joint_at_[index]).count());
            }

            auto &localization = message.status.emplace_back();
            localization.name = std::string(get_fully_qualified_name()) + "/localization";
            const auto global = localization_history_->latest(sample_at, localization_timeout_);
            localization.level = global.status == LookupStatus::valid
                                     ? DiagnosticStatus::OK
                                     : global.status == LookupStatus::expired
                                           ? DiagnosticStatus::STALE
                                           : global.status == LookupStatus::invalid
                                                 ? DiagnosticStatus::ERROR
                                                 : DiagnosticStatus::WARN;
            localization.message = global.status == LookupStatus::valid
                                       ? "Localization available"
                                       : global.status == LookupStatus::expired
                                             ? "Localization timeout"
                                             : global.status == LookupStatus::invalid
                                                   ? "Localization invalid"
                                                   : "Waiting for localization input";
            add(localization, "position_valid", global.value && global.value->position.valid ? "1" : "0");
            add(localization, "orientation_valid", global.value && global.value->orientation.valid ? "1" : "0");
            add(localization, "linear_velocity_valid", global.value && global.value->linear_velocity.valid ? "1" : "0");
            add(localization, "angular_velocity_valid",
                global.value && global.value->angular_velocity.valid ? "1" : "0");
            add_number(localization, "history_size", localization_history_->size(sample_at));

            auto &communication = message.status.emplace_back();
            communication.name = std::string(get_fully_qualified_name()) + "/communication";
            const bool status_missing = last_host_status_at_ == SteadyClock::time_point{};
            const bool status_stale = !status_missing && sample_at - last_host_status_at_ >= comm_timeout_;
            if (status_missing) {
                communication.level = DiagnosticStatus::WARN;
                communication.message = "Waiting for host_comm status";
            } else if (status_stale) {
                communication.level = DiagnosticStatus::STALE;
                communication.message = "host_comm status timeout";
            } else if (!host_connected_) {
                communication.level = DiagnosticStatus::ERROR;
                communication.message = "Communication disconnected";
            } else {
                communication.level = DiagnosticStatus::OK;
                communication.message = "Communication connected";
            }
            add(communication, "connected", !status_missing && !status_stale && host_connected_ ? "1" : "0");
            add_number(communication, "host_status_age_ms",
                       status_missing
                           ? -1
                           : std::chrono::duration_cast<Milliseconds>(sample_at - last_host_status_at_).count());
            add_number(communication, "host_status_level", static_cast<int>(host_status_level_));
            status_publisher_->publish(message);
        }

        std::string imu_frame_id_, imu_target_frame_id_, last_invalid_reason_;
        std::unique_ptr<ImuTransform> imu_transform_;
        std::unique_ptr<StateBuffer<LocalState> > history_;
        std::unique_ptr<StateBuffer<JointState> > joint_history_;
        std::unique_ptr<StateBuffer<LocalizationState> > localization_history_;
        std::size_t history_capacity_{};
        Milliseconds imu_timeout_{500}, joint_timeout_{500}, localization_timeout_{1000}, comm_timeout_{1500};
        SteadyClock::time_point last_valid_at_{}, last_invalid_at_{}, last_host_status_at_{};
        SteadyClock::time_point frequency_sample_at_ = SteadyClock::now();
        SteadyClock::time_point last_joint_at_{}, last_invalid_joint_at_{};
        std::array<SteadyClock::time_point, 3> joint_at_{};
        std::array<std::int64_t, 3> joint_stamp_ns_{};
        std::array<double, 3> joint_position_rad_{};
        std::int64_t last_receive_time_ns_{}, last_imu_stamp_ns_{};
        std::int64_t last_joint_stamp_ns_{};
        std::uint64_t received_count_{}, accepted_count_{}, invalid_count_{};
        std::uint64_t duplicate_count_{}, out_of_order_count_{}, frequency_sample_count_{};
        std::uint64_t received_joints_{}, accepted_joints_{}, invalid_joints_{};
        bool orientation_available_ = false, host_connected_ = false;
        std::uint8_t host_status_level_ = DiagnosticStatus::STALE;
        rclcpp::Subscription<ImuMessage>::SharedPtr imu_subscription_;
        rclcpp::Subscription<JointMessage>::SharedPtr joint_subscription_;
        rclcpp::Subscription<DiagnosticArray>::SharedPtr host_status_subscription_;
        rclcpp::Publisher<ImuMessage>::SharedPtr imu_publisher_;
        rclcpp::Publisher<JointMessage>::SharedPtr joint_publisher_;
        rclcpp::Publisher<DiagnosticArray>::SharedPtr status_publisher_;
        rclcpp::TimerBase::SharedPtr status_timer_;
    };
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<robot_state::RobotStateNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("robot_state"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}
