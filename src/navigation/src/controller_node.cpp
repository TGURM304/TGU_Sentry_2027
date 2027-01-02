#include "tracker.hpp"

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace navigation {
namespace {
using SteadyClock = std::chrono::steady_clock;
using Path = nav_msgs::msg::Path;
using Grid = nav_msgs::msg::OccupancyGrid;
using Odom = nav_msgs::msg::Odometry;
using Pose = geometry_msgs::msg::PoseStamped;
using TwistStamped = geometry_msgs::msg::TwistStamped;
using PointStamped = geometry_msgs::msg::PointStamped;
using Flag = std_msgs::msg::Bool;
using Status = std_msgs::msg::String;

bool extract_yaw(const geometry_msgs::msg::Quaternion &q, double &yaw) {
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
        return false;
    const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!std::isfinite(norm) || norm <= 1e-6) return false;
    const double x = q.x / norm;
    const double y = q.y / norm;
    const double z = q.z / norm;
    const double w = q.w / norm;
    yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    return std::isfinite(yaw);
}

bool valid_grid(const Grid &m, const std::string &map_frame) {
    const auto &i = m.info;
    const auto &p = i.origin.position;
    return m.header.frame_id == map_frame && i.resolution >= 0.005 && i.resolution <= 1.0 &&
           i.width > 0 && i.height > 0 && i.width <= 2048 && i.height <= 2048 &&
           static_cast<std::size_t>(i.width) * static_cast<std::size_t>(i.height) == m.data.size() &&
           std::isfinite(p.x + p.y + p.z) && std::abs(i.origin.orientation.w) > 0.999999;
}

bool trackable_planner_status(const std::string &status) {
    return status == "planned" || status == "goal_adjusted" || status == "recovering";
}

class NavigationControllerNode final : public rclcpp::Node {
public:
    NavigationControllerNode() : Node("navigation_controller") {
        // 连接与话题参数
        const auto path_topic = declare_parameter("path_topic", std::string("/navigation/path"));
        const auto planner_status_topic =
            declare_parameter("planner_status_topic", std::string("/navigation/status"));
        const auto pose_topic =
            declare_parameter("pose_topic", std::string("/lio/localization/pose"));
        const auto odom_topic =
            declare_parameter("odom_topic", std::string("/lio/localization/odometry"));
        const auto location_valid_topic =
            declare_parameter("localization_valid_topic", std::string("/lio/localization/valid"));
        const auto world_valid_topic =
            declare_parameter("world_valid_topic", std::string("/world_model/valid"));
        const auto local_map_topic =
            declare_parameter("local_map_topic", std::string("/world_model/local/occupancy"));
        const auto cmd_vel_topic =
            declare_parameter("cmd_vel_topic", std::string("/motion_control/cmd_vel"));
        base_frame_id_ = declare_parameter("base_frame_id", std::string("base_link"));
        map_frame_id_ = declare_parameter("map_frame_id", std::string("map"));

        // 运行周期与超时参数
        const double control_hz = declare_parameter("control_hz", 50.0);
        timeout_s_ = declare_parameter("timeout_s", 0.5);
        path_timeout_s_ = declare_parameter("path_timeout_s", 2.0);
        stop_hold_s_ = declare_parameter("stop_hold_s", 0.3);
        publish_zero_when_idle_ = declare_parameter("publish_zero_when_idle", false);
        if (base_frame_id_.empty() || map_frame_id_.empty() ||
            !std::isfinite(control_hz) || control_hz <= 0.0 ||
            !std::isfinite(timeout_s_) || timeout_s_ <= 0.0 ||
            !std::isfinite(path_timeout_s_) || path_timeout_s_ <= 0.0 ||
            !std::isfinite(stop_hold_s_) || stop_hold_s_ < 0.0) {
            throw std::invalid_argument("路径跟踪控制节点周期或超时参数无效");
        }

        // 跟踪器选择与算法参数
        const auto tracker_type = declare_parameter("tracker_type", std::string("pure_pursuit"));
        TrackerConfig cfg;
        cfg.max_speed = declare_parameter("max_speed", cfg.max_speed);
        cfg.recovery_max_speed = declare_parameter("recovery_max_speed", cfg.recovery_max_speed);
        cfg.min_speed = declare_parameter("min_speed", cfg.min_speed);
        cfg.max_accel = declare_parameter("max_accel", cfg.max_accel);
        cfg.max_decel = declare_parameter("max_decel", cfg.max_decel);
        cfg.lookahead_min_m = declare_parameter("lookahead_min_m", cfg.lookahead_min_m);
        cfg.lookahead_max_m = declare_parameter("lookahead_max_m", cfg.lookahead_max_m);
        cfg.lookahead_gain = declare_parameter("lookahead_gain", cfg.lookahead_gain);
        cfg.goal_tolerance_m = declare_parameter("goal_tolerance_m", cfg.goal_tolerance_m);
        cfg.goal_hysteresis_m = declare_parameter("goal_hysteresis_m", cfg.goal_hysteresis_m);
        cfg.goal_approach_kp = declare_parameter("goal_approach_kp", cfg.goal_approach_kp);
        cfg.curvature_slowdown_angle_rad =
            declare_parameter("curvature_slowdown_angle_rad", cfg.curvature_slowdown_angle_rad);
        cfg.min_corner_speed_ratio =
            declare_parameter("min_corner_speed_ratio", cfg.min_corner_speed_ratio);
        cfg.max_path_deviation_m =
            declare_parameter("max_path_deviation_m", cfg.max_path_deviation_m);
        cfg.local_obstacle_check =
            declare_parameter("local_obstacle_check", cfg.local_obstacle_check);
        cfg.obstacle_check_distance_m =
            declare_parameter("obstacle_check_distance_m", cfg.obstacle_check_distance_m);
        cfg.collision_radius_m = declare_parameter("collision_radius_m", cfg.collision_radius_m);
        cfg.occupied_threshold = declare_parameter("occupied_threshold", cfg.occupied_threshold);

        local_obstacle_check_ = cfg.local_obstacle_check;
        occupied_threshold_ = cfg.occupied_threshold;
        tracker_ = create_tracker(tracker_type, cfg);

        // 与 motion_control 保持相同的 SensorDataQoS，避免排队积压旧速度指令
        cmd_pub_ = create_publisher<TwistStamped>(
            cmd_vel_topic, rclcpp::SensorDataQoS().keep_last(1));
        status_pub_ = create_publisher<Status>("~/status", 1);
        target_pub_ = create_publisher<PointStamped>("~/target_point", 1);
        predicted_pub_ = create_publisher<Path>("~/predicted_path", 1);

        path_sub_ = create_subscription<Path>(path_topic, 1, [this](Path::ConstSharedPtr m) {
            if (m->header.frame_id != map_frame_id_) {
                path_.reset();
                return;
            }
            path_ = m;
            path_rx_at_ = SteadyClock::now();
        });
        planner_status_sub_ = create_subscription<Status>(
            planner_status_topic, 1, [this](const Status &m) {
                planner_status_ = m.data;
                planner_status_rx_at_ = SteadyClock::now();
            });
        pose_sub_ = create_subscription<Pose>(pose_topic, 5, [this](Pose::ConstSharedPtr m) {
            double yaw = 0.0;
            if (m->header.frame_id != map_frame_id_ ||
                !std::isfinite(m->pose.position.x) || !std::isfinite(m->pose.position.y) ||
                !extract_yaw(m->pose.orientation, yaw)) {
                pose_.reset();
                return;
            }
            pose_ = m;
        });
        odom_sub_ = create_subscription<Odom>(odom_topic, 5, [this](Odom::ConstSharedPtr m) {
            const auto &v = m->twist.twist.linear;
            if (m->child_frame_id != base_frame_id_ || !std::isfinite(v.x) || !std::isfinite(v.y)) {
                odom_.reset();
                return;
            }
            odom_ = m;
        });
        location_sub_ = create_subscription<Flag>(
            location_valid_topic, 1, [this](const Flag &m) {
                location_stamp_ns_ = m.data ? now().nanoseconds() : 0;
            });
        world_sub_ = create_subscription<Flag>(
            world_valid_topic, 1, [this](const Flag &m) {
                world_stamp_ns_ = m.data ? now().nanoseconds() : 0;
            });
        if (local_obstacle_check_) {
            local_map_sub_ = create_subscription<Grid>(
                local_map_topic, 1, [this](Grid::ConstSharedPtr m) {
                    local_map_ = valid_grid(*m, map_frame_id_) ? m : nullptr;
                });
        }

        const auto period = std::chrono::nanoseconds(
            static_cast<std::int64_t>(1'000'000'000.0 / control_hz));
        timer_ = create_wall_timer(period, [this] { tick(); });
        RCLCPP_INFO(get_logger(), "路径跟踪控制器已启动，算法: %s，频率: %.1f Hz",
                    tracker_type.c_str(), control_hz);
    }

private:
    bool fresh_ros(std::int64_t stamp_ns, std::int64_t now_ns, double limit_s) const {
        return stamp_ns > 0 && std::abs(now_ns - stamp_ns) <= limit_s * 1e9;
    }

    bool fresh_steady(SteadyClock::time_point rx, SteadyClock::time_point now_steady,
                      double limit_s) const {
        if (rx == SteadyClock::time_point{}) return false;
        const double age = std::chrono::duration<double>(now_steady - rx).count();
        return age >= 0.0 && age <= limit_s;
    }

    void publish_cmd(double vx_base, double vy_base) {
        TwistStamped msg;
        msg.header.stamp = now();
        msg.header.frame_id = base_frame_id_;
        msg.twist.linear.x = vx_base;
        msg.twist.linear.y = vy_base;
        msg.twist.linear.z = 0.0;
        msg.twist.angular.x = 0.0;
        msg.twist.angular.y = 0.0;
        // 底盘小陀螺角速度由 motion_control 统一归属与叠加，导航侧固定置零
        msg.twist.angular.z = 0.0;
        cmd_pub_->publish(msg);
    }

    void handle_stop(SteadyClock::time_point now_steady, const std::string &state) {
        if (active_motion_) {
            active_motion_ = false;
            stop_until_ = now_steady + std::chrono::duration_cast<SteadyClock::duration>(
                                           std::chrono::duration<double>(stop_hold_s_));
        }
        if (publish_zero_when_idle_ || now_steady <= stop_until_) {
            publish_cmd(0.0, 0.0);
        }
        report_status(state);
    }

    void report_status(const std::string &state) {
        Status msg;
        msg.data = state;
        status_pub_->publish(msg);
        if (state != last_status_) {
            RCLCPP_INFO(get_logger(), "跟踪状态: %s", state.c_str());
            last_status_ = state;
        }
    }

    void publish_debug(const TrackingOutput &output) {
        const auto stamp = now();
        if (target_pub_->get_subscription_count() > 0 && output.has_target_point) {
            PointStamped pt;
            pt.header.stamp = stamp;
            pt.header.frame_id = map_frame_id_;
            pt.point.x = output.target_point.x();
            pt.point.y = output.target_point.y();
            pt.point.z = pose_ ? pose_->pose.position.z : 0.0;
            target_pub_->publish(pt);
        }
        if (predicted_pub_->get_subscription_count() > 0) {
            Path traj;
            traj.header.stamp = stamp;
            traj.header.frame_id = map_frame_id_;
            traj.poses.reserve(output.predicted_trajectory.size());
            const double z = pose_ ? pose_->pose.position.z : 0.0;
            for (const auto &p : output.predicted_trajectory) {
                auto &ps = traj.poses.emplace_back();
                ps.header = traj.header;
                ps.pose.position.x = p.x();
                ps.pose.position.y = p.y();
                ps.pose.position.z = z;
                ps.pose.orientation.w = 1.0;
            }
            predicted_pub_->publish(traj);
        }
    }

    void tick() {
        const auto now_steady = SteadyClock::now();
        const auto now_ns = now().nanoseconds();
        double dt = 0.02;
        if (last_tick_ != SteadyClock::time_point{}) {
            dt = std::clamp(std::chrono::duration<double>(now_steady - last_tick_).count(),
                            0.001, 0.1);
        }
        last_tick_ = now_steady;

        const bool sensor_ready =
            pose_ != nullptr &&
            fresh_ros(location_stamp_ns_, now_ns, timeout_s_) &&
            fresh_ros(world_stamp_ns_, now_ns, timeout_s_) &&
            fresh_ros(rclcpp::Time(pose_->header.stamp).nanoseconds(), now_ns, timeout_s_) &&
            (!local_obstacle_check_ ||
             (local_map_ != nullptr &&
              fresh_ros(rclcpp::Time(local_map_->header.stamp).nanoseconds(), now_ns, timeout_s_)));
        if (!sensor_ready) {
            tracker_->reset();
            handle_stop(now_steady, "waiting_input");
            return;
        }

        const bool path_ready =
            path_ != nullptr && !path_->poses.empty() &&
            fresh_steady(path_rx_at_, now_steady, path_timeout_s_) &&
            fresh_steady(planner_status_rx_at_, now_steady, path_timeout_s_) &&
            trackable_planner_status(planner_status_);
        if (!path_ready) {
            tracker_->reset();
            handle_stop(now_steady, "idle");
            return;
        }

        double yaw = 0.0;
        if (!extract_yaw(pose_->pose.orientation, yaw)) {
            tracker_->reset();
            handle_stop(now_steady, "waiting_input");
            return;
        }

        TrackingInput input;
        input.position = Eigen::Vector2d(pose_->pose.position.x, pose_->pose.position.y);
        input.yaw = yaw;
        input.dt = dt;
        input.recovering = (planner_status_ == "recovering");
        input.path.reserve(path_->poses.size());
        for (const auto &ps : path_->poses) {
            input.path.emplace_back(ps.pose.position.x, ps.pose.position.y);
        }

        if (odom_ != nullptr &&
            fresh_ros(rclcpp::Time(odom_->header.stamp).nanoseconds(), now_ns, timeout_s_)) {
            const double c = std::cos(yaw);
            const double s = std::sin(yaw);
            const double vx = odom_->twist.twist.linear.x;
            const double vy = odom_->twist.twist.linear.y;
            input.velocity_map = Eigen::Vector2d(c * vx - s * vy, s * vx + c * vy);
            input.has_odometry_velocity = true;
        }

        LocalCostmap costmap;
        if (local_obstacle_check_ && local_map_ != nullptr) {
            costmap.origin_x = local_map_->info.origin.position.x;
            costmap.origin_y = local_map_->info.origin.position.y;
            costmap.resolution = local_map_->info.resolution;
            costmap.width = static_cast<int>(local_map_->info.width);
            costmap.height = static_cast<int>(local_map_->info.height);
            costmap.occupied_threshold = occupied_threshold_;
            costmap.data = &local_map_->data;
            input.local_map = &costmap;
        }

        const TrackingOutput output = tracker_->compute(input);
        publish_debug(output);
        if (output.state == TrackingState::TRACKING || output.state == TrackingState::RECOVERING) {
            active_motion_ = true;
            publish_cmd(output.velocity_base.x(), output.velocity_base.y());
            report_status(tracking_state_name(output.state));
        } else {
            handle_stop(now_steady, tracking_state_name(output.state));
        }
    }

    std::string base_frame_id_;
    std::string map_frame_id_;
    double timeout_s_ = 0.5;
    double path_timeout_s_ = 2.0;
    double stop_hold_s_ = 0.3;
    bool publish_zero_when_idle_ = false;
    bool local_obstacle_check_ = true;
    int occupied_threshold_ = 50;

    std::unique_ptr<PathTracker> tracker_;
    std::int64_t location_stamp_ns_ = 0;
    std::int64_t world_stamp_ns_ = 0;
    SteadyClock::time_point last_tick_{};
    SteadyClock::time_point path_rx_at_{};
    SteadyClock::time_point planner_status_rx_at_{};
    SteadyClock::time_point stop_until_{};
    bool active_motion_ = false;
    std::string planner_status_;
    std::string last_status_;

    Path::ConstSharedPtr path_;
    Pose::ConstSharedPtr pose_;
    Odom::ConstSharedPtr odom_;
    Grid::ConstSharedPtr local_map_;

    rclcpp::Publisher<TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Publisher<Status>::SharedPtr status_pub_;
    rclcpp::Publisher<PointStamped>::SharedPtr target_pub_;
    rclcpp::Publisher<Path>::SharedPtr predicted_pub_;
    rclcpp::Subscription<Path>::SharedPtr path_sub_;
    rclcpp::Subscription<Status>::SharedPtr planner_status_sub_;
    rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
    rclcpp::Subscription<Flag>::SharedPtr location_sub_;
    rclcpp::Subscription<Flag>::SharedPtr world_sub_;
    rclcpp::Subscription<Grid>::SharedPtr local_map_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace
}  // namespace navigation

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<navigation::NavigationControllerNode>());
    rclcpp::shutdown();
    return 0;
}
