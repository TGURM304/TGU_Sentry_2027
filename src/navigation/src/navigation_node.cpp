#include "planner.hpp"
#include "recovery.hpp"

#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <cmath>
#include <future>

namespace navigation {
using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseStamped;
using Goals = geometry_msgs::msg::PoseArray;
using Flag = std_msgs::msg::Bool;
using Status = std_msgs::msg::String;
using Markers = visualization_msgs::msg::MarkerArray;

class Navigation final : public rclcpp::Node {
public:
    Navigation() : Node("navigation") {
        timeout_ = declare_parameter("timeout_s", 0.5);
        map_timeout_ = declare_parameter("map_timeout_s", 1.5);
        options_.radius = declare_parameter("inflation_radius_m", 0.4);
        options_.margin = declare_parameter("cost_margin_m", 0.25);
        options_.body = declare_parameter("body_radius_m", 0.0);
        options_.threshold = declare_parameter("occupied_threshold", 50);
        options_.max_hole = declare_parameter("max_hole_cells", 0);
        options_.switch_gain = declare_parameter("path_switch_gain", 0.1);
        options_.deviation_cost = declare_parameter("path_deviation_cost", 0.2);
        options_.switch_frames = declare_parameter("switch_confirm_frames", 3);
        options_.recovery = declare_parameter("recovery.enabled", false);
        options_.allow_start_overlap = declare_parameter("recovery.allow_start_overlap", false);
        options_.release_frames = declare_parameter("recovery.release_frames", 3);
        options_.collision_radius = declare_parameter("recovery.collision_radius_m", 0.05);
        options_.search_radius = declare_parameter("recovery.search_radius_m", 0.8);
        options_.angle_step = declare_parameter("recovery.angle_step_deg", 5.0);
        options_.goal_tolerance = declare_parameter("recovery.goal_tolerance_m", 0.3);
        retry_interval_ = declare_parameter("recovery.retry_interval_s", 0.5);
        auto &opt = options_.optimizer;
        opt.enabled = declare_parameter("optimizer.enabled", opt.enabled);
        opt.speed = declare_parameter("optimizer.max_speed", opt.speed);
        opt.acceleration = declare_parameter("optimizer.max_acceleration", opt.acceleration);
        opt.dt = declare_parameter("optimizer.sample_dt", opt.dt);
        opt.range = declare_parameter("optimizer.corridor_range", opt.range);
        opt.shrink = declare_parameter("optimizer.corridor_shrink", opt.shrink);
        opt.max_cost_ratio = declare_parameter("optimizer.max_cost_ratio", opt.max_cost_ratio);
        opt.iterations = declare_parameter("optimizer.max_iterations", opt.iterations);
        opt.budget_ms = declare_parameter("optimizer.time_limit_ms", opt.budget_ms);
        if (opt.enabled && !(opt.speed > 0 && opt.acceleration > 0 && opt.dt >= 0.001 && opt.dt <= 1 &&
              opt.range > 0 && opt.range <= 100 && opt.shrink >= 0 && opt.shrink * 2 < opt.range &&
              opt.max_cost_ratio >= 1 && std::isfinite(opt.max_cost_ratio) &&
              opt.iterations > 0 && opt.iterations <= 10 && opt.budget_ms > 0 &&
              opt.budget_ms < timeout_ * 1000 && std::isfinite(float(opt.speed + opt.acceleration))))
            throw std::invalid_argument("路径优化参数无效，优化预算需小于定位超时");
        if (options_.recovery && !(options_.collision_radius > 0 && options_.collision_radius < options_.radius &&
              options_.release_frames > 0 && options_.search_radius > 0 &&
              options_.angle_step >= 1 && options_.angle_step <= 90 &&
              options_.goal_tolerance >= 0 && std::isfinite(options_.goal_tolerance) &&
              retry_interval_ >= 0 && std::isfinite(retry_interval_ + options_.search_radius)))
            throw std::invalid_argument("脱困参数无效，碰撞半径需小于膨胀半径");
        if (!(timeout_ > 0 && map_timeout_ > 0 && options_.radius > 0 && options_.body >= 0 &&
              options_.margin >= 0 && std::isfinite(options_.margin) &&
              options_.switch_gain >= 0 && options_.switch_gain < 1 && options_.switch_frames > 0 &&
              options_.deviation_cost >= 0 && options_.deviation_cost <= 1 &&
              options_.threshold > 0 && options_.threshold <= 100 && options_.max_hole >= 0 &&
              options_.max_hole <= 16 && std::isfinite(timeout_ + map_timeout_ + options_.radius + options_.body)))
            throw std::invalid_argument("导航参数无效");

        path_ = create_publisher<Path>("~/path", 1);
        raw_ = create_publisher<Path>("~/raw_path", 1);
        corridor_ = create_publisher<Markers>("~/corridor", 1);
        adjusted_ = create_publisher<Goals>("~/adjusted_goal", 1);
        cost_ = create_publisher<Grid>("~/costmap", 1);
        status_ = create_publisher<Status>("~/status", 1);
        goal_sub_ = create_subscription<Pose>("~/goal", 1, [this](Pose::ConstSharedPtr m) {
            goal_ = valid(*m) ? m : nullptr;
            clear(goal_ ? "planning" : "invalid_goal");
        });
        pose_sub_ = create_subscription<Pose>("/robot_state/pose", 1, [this](Pose::ConstSharedPtr m) {
            pose_ = valid(*m) ? m : nullptr;
        });
        if (declare_parameter("use_static", false))
            static_sub_ = create_subscription<Grid>("/world_model/static/occupancy", 1,
                [this](Grid::ConstSharedPtr m) { prior_ = m; });
        if (options_.recovery)
            local_sub_ = create_subscription<Grid>("/world_model/local/occupancy", 1,
                [this](Grid::ConstSharedPtr m) {
                    local_ = valid(*m) ? m : nullptr;
                    if (!local_ && ready_) clear("waiting_local");
                });
        map_sub_ = create_subscription<Grid>("/world_model/global/occupancy", 1,
            [this](Grid::ConstSharedPtr m) {
                if (!valid(*m)) {
                    grid_.reset();
                    clear("waiting_map");
                    return;
                }
                grid_ = m;
                dirty_ = true;
            });
        auto watch = [this](const char *topic, int64_t &stamp) {
            return create_subscription<Flag>(topic, 1, [this, &stamp](const Flag &m) {
                stamp = m.data ? now().nanoseconds() : 0;
                if (!m.data && ready_) clear("waiting_input");
            });
        };
        location_ = watch("/robot_state/localization_valid", location_stamp_);
        world_ = watch("/world_model/valid", world_stamp_);
        timer_ = create_wall_timer(50ms, [this] { tick(); });
    }

private:
    static bool valid(const Grid &m) {
        const auto &i = m.info;
        const auto &p = i.origin.position;
        return m.header.frame_id == "map" && i.resolution >= 0.005 && i.resolution <= 1 &&
               i.width <= 2048 && i.height <= 2048 && size_t(i.width) * i.height == m.data.size() &&
               std::isfinite(p.x + p.y + p.z) && std::abs(i.origin.orientation.w) > 0.999999 &&
               std::ranges::any_of(m.data, [](int v) { return v >= 0; });
    }

    void publishPath(const Path &path, bool adjusted) {
        path_->publish(path);
        if (raw_->get_subscription_count()) raw_->publish(previous_.poses.empty() ? path : previous_);
        if (corridor_->get_subscription_count()) {
            Markers msg;
            auto &lines = msg.markers.emplace_back();
            lines.header = path.header;
            lines.ns = "sfc";
            lines.type = lines.LINE_LIST;
            lines.pose.orientation.w = 1;
            lines.scale.x = 0.015;
            lines.color.g = 0.85f;
            lines.color.b = 1.f;
            lines.color.a = 0.8f;
            for (const auto &b : curve_.boxes) {
                if (b[0] == b[2] && b[1] == b[3]) continue;
                for (int i : {0, 1, 1, 2, 2, 3, 3, 0}) {
                    auto &p = lines.points.emplace_back();
                    p.x = origin_.x + b[i == 1 || i == 2 ? 2 : 0];
                    p.y = origin_.y + b[i >= 2 ? 3 : 1];
                    p.z = origin_.z + 0.02;
                }
            }
            lines.action = lines.points.empty() ? lines.DELETE : lines.ADD;
            corridor_->publish(msg);
        }
        if (adjusted_->get_subscription_count()) {
            Goals msg;
            msg.header = path.header;
            if (adjusted) msg.poses.push_back(path.poses.back().pose);
            adjusted_->publish(msg);
        }
    }

    static bool valid(const Pose &p) {
        return p.header.frame_id == "map" && std::isfinite(p.pose.position.x) &&
               std::isfinite(p.pose.position.y);
    }

    bool localCovers(const Point &p) const {
        const auto &i = local_->info;
        const double x = p.x - i.origin.position.x, y = p.y - i.origin.position.y;
        return x >= 0 && y >= 0 && x < i.width * i.resolution && y < i.height * i.resolution;
    }

    void report(const std::string &state, const std::string &reason = {}) {
        Status msg;
        msg.data = state;
        status_->publish(msg);
        if (state == state_ && reason == reason_) return;
        if (reason.empty()) {
            RCLCPP_INFO(get_logger(), "规划状态: %s", state.c_str());
        } else {
            const auto &target = goal_->pose.position;
            RCLCPP_WARN(get_logger(), "规划状态: %s，%s，map 起点 (%.2f, %.2f)，请求目标 (%.2f, %.2f)",
                        state.c_str(), reason.c_str(), start_.x, start_.y, target.x, target.y);
        }
        state_ = state;
        reason_ = reason;
    }

    void clear(const std::string &state) {
        ++generation_;
        failed_at_ = 0;
        previous_.poses.clear();
        curve_ = {};
        confirmed_ = {};
        ready_ = false;
        dirty_ = true;
        Path empty;
        empty.header.frame_id = "map";
        empty.header.stamp = now();
        publishPath(empty, false);
        report(state);
    }

    void tick() {
        const auto t = now().nanoseconds();
        auto fresh = [t](int64_t stamp, double limit) {
            return stamp > 0 && std::abs(t - stamp) <= limit * 1e9;
        };
        if (!grid_ || !pose_ || !fresh(location_stamp_, timeout_) || !fresh(world_stamp_, timeout_) ||
            !fresh(rclcpp::Time(pose_->header.stamp).nanoseconds(), timeout_) ||
            !fresh(rclcpp::Time(grid_->header.stamp).nanoseconds(), map_timeout_)) {
            if (ready_ || state_ == "planning") clear("waiting_input");
            return;
        }
        const auto &p = pose_->pose.position;
        if (local_sub_ && (!local_ || !localCovers(p) ||
                           !fresh(rclcpp::Time(local_->header.stamp).nanoseconds(), timeout_))) {
            if (state_ != "waiting_local") clear("waiting_local");
            return;
        }
        ready_ = true;
        const bool debug = cost_->get_subscription_count() > 0;
        if (!goal_ && !debug) return;
        if (static_sub_ && (!prior_ || prior_->header != grid_->header || prior_->info != grid_->info ||
                            prior_->data.size() != grid_->data.size())) {
            if (!prior_ || !fresh(rclcpp::Time(prior_->header.stamp).nanoseconds(), map_timeout_)) {
                if (state_ != "waiting_static") clear("waiting_static");
            }
            return;
        }

        // 工作线程只读取快照，目标替换、断流或地图重置后丢弃旧结果
        if (job_.valid()) {
            if (job_.wait_for(0ms) != std::future_status::ready) return;
            auto result = job_.get();
            if (generation_ == active_ && !dirty_ && (!local_sub_ || fresh(local_stamp_, timeout_))) {
                if (!result.cost.data.empty()) cost_->publish(result.cost);
                if (goal_) {
                    previous_ = std::move(result.raw);
                    curve_ = std::move(result.curve);
                    publishPath(result.path, result.adjusted);
                    if (result.fallback)
                        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000, "路径优化未通过，保留原折线");
                    confirmed_ = result.confirmed;
                    failed_at_ = previous_.poses.empty() ? t : 0;
                    report(result.status, result.reason);
                }
            }
        }
        if (local_sub_ && failed_at_ && t >= failed_at_ && t - failed_at_ < retry_interval_ * 1e9) return;
        const auto stamp = local_ ? rclcpp::Time(local_->header.stamp).nanoseconds() : 0;
        if (!dirty_ && stamp == local_stamp_ && std::hypot(start_.x - p.x, start_.y - p.y) < 0.15) return;
        local_stamp_ = stamp;
        start_ = p;
        origin_ = grid_->info.origin.position;
        dirty_ = false;
        active_ = generation_;
        job_ = std::async(std::launch::async, [grid = grid_, prior = prior_, start = start_, goal = goal_,
                          local = local_, options = options_, previous = previous_, confirmed = confirmed_,
                          cached = std::move(curve_), debug]() mutable {
            const auto *target = goal ? &goal->pose.position : nullptr;
            if (!prior && !local) return plan(*grid, start, target, options, debug, previous, confirmed, std::move(cached));
            // 静态空地只填实时未知，任一层障碍都保留
            Grid fused = *grid;
            if (prior) {
                for (size_t i = 0; i < fused.data.size(); ++i)
                    if (fused.data[i] < 0 || prior->data[i] == 100) fused.data[i] = prior->data[i];
            }
            if (local) {
                if (addLocalObstacles(fused, *local, start, options)) options.allow_start_overlap = false;
                fused.header.stamp = local->header.stamp;
            }
            return plan(fused, start, target, options, debug, previous, confirmed, std::move(cached));
        });
    }

    double timeout_, map_timeout_, retry_interval_;
    MapOptions options_;
    int64_t location_stamp_ = 0, world_stamp_ = 0;
    uint64_t generation_ = 0, active_ = 0;
    bool dirty_ = false, ready_ = false;
    std::string state_, reason_;
    Point start_, origin_;
    Path previous_;
    Curve curve_;
    Confirmation confirmed_;
    int64_t local_stamp_ = 0, failed_at_ = 0;
    Grid::ConstSharedPtr grid_, prior_, local_;
    Pose::ConstSharedPtr pose_, goal_;
    std::future<Result> job_;
    rclcpp::Publisher<Path>::SharedPtr path_, raw_;
    rclcpp::Publisher<Markers>::SharedPtr corridor_;
    rclcpp::Publisher<Goals>::SharedPtr adjusted_;
    rclcpp::Publisher<Grid>::SharedPtr cost_;
    rclcpp::Publisher<Status>::SharedPtr status_;
    rclcpp::Subscription<Pose>::SharedPtr pose_sub_, goal_sub_;
    rclcpp::Subscription<Grid>::SharedPtr map_sub_, static_sub_, local_sub_;
    rclcpp::Subscription<Flag>::SharedPtr location_, world_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace navigation

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<navigation::Navigation>());
    rclcpp::shutdown();
    return 0;
}
