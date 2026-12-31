#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interfaces/srv/save_map.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int64.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace world_model {
namespace fs = std::filesystem;
using Grid = nav_msgs::msg::OccupancyGrid;
using Pose = geometry_msgs::msg::PoseStamped;
using Flag = std_msgs::msg::Bool;
using Epoch = std_msgs::msg::Int64;
using Save = interfaces::srv::SaveMap;

class MapSaver final : public rclcpp::Node {
public:
    MapSaver() : Node("mapping") {
        timeout_ = declare_parameter("timeout_s", 0.5);
        map_timeout_ = timeout_ + 2 * declare_parameter("map_period_s", 0.5);
        threshold_ = declare_parameter("occupied_threshold", 50);
        if (!(timeout_ > 0 && map_timeout_ > timeout_ && threshold_ > 0 && threshold_ <= 100))
            throw std::invalid_argument("地图保存参数无效");
        epoch_sub_ = create_subscription<Epoch>("/lio/epoch", rclcpp::QoS(1).transient_local(),
            [this](const Epoch &m) {
                if (epoch_ == m.data) return;
                epoch_ = m.data;
                initial_.reset();
                grid_.reset();
                location_ = world_ = 0;
            });
        pose_sub_ = create_subscription<Pose>("/robot_state/pose", 5, [this](Pose::ConstSharedPtr p) {
            const auto stamp = rclcpp::Time(p->header.stamp).nanoseconds();
            if (initial_ || !epoch_ || stamp < epoch_ || !fresh(stamp, timeout_) ||
                !fresh(location_, timeout_) || p->header.frame_id != "map") return;
            const auto &q = p->pose.orientation;
            const auto &v = p->pose.position;
            if (!std::isfinite(v.x + v.y) || !(std::abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) < 1e-4))
                return;
            yaw_ = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
            initial_ = p;
            RCLCPP_INFO(get_logger(), "已记录初始位姿 x=%.3f y=%.3f yaw=%.3f rad", v.x, v.y, yaw_);
        });
        location_sub_ = create_subscription<Flag>("/robot_state/localization_valid", 1, [this](const Flag &m) {
            location_ = m.data ? now().nanoseconds() : 0;
            if (!m.data) grid_.reset();
        });
        world_sub_ = create_subscription<Flag>("/world_model/valid", 1, [this](const Flag &m) {
            world_ = m.data ? now().nanoseconds() : 0;
            if (!m.data) grid_.reset();
        });
        grid_sub_ = create_subscription<Grid>("/world_model/global/occupancy", 1,
            [this](Grid::ConstSharedPtr g) { grid_ = g; });
        service_ = create_service<Save>("~/save_map",
            [this](Save::Request::SharedPtr req, Save::Response::SharedPtr res) {
                try {
                    save(req->directory);
                    res->success = true;
                    res->message = "已保存地图和初始位姿: " + req->directory;
                } catch (const std::exception &e) {
                    res->success = false;
                    res->message = e.what();
                }
            });
    }

private:
    bool fresh(int64_t t, double limit) {
        return t > 0 && std::abs(now().nanoseconds() - t) <= limit * 1e9;
    }

    void save(const fs::path &dir) {
        if (!dir.is_absolute()) throw std::runtime_error("请指定绝对路径");
        if (!initial_ || !grid_ || !fresh(location_, timeout_) || !fresh(world_, timeout_))
            throw std::runtime_error("尚无有效初始位姿、定位或全局地图");
        const auto &g = *grid_;
        const auto &m = g.info;
        const auto &o = m.origin.position;
        const auto stamp = rclcpp::Time(g.header.stamp).nanoseconds();
        if (stamp < epoch_ || !fresh(stamp, map_timeout_) || g.header.frame_id != "map" ||
            !(m.resolution > 0 && std::isfinite(m.resolution + o.x + o.y)) ||
            !(std::abs(m.origin.orientation.w) > 0.999999) ||
            size_t(m.width) * m.height != g.data.size() ||
            std::none_of(g.data.begin(), g.data.end(), [](int v) { return v >= 0; }))
            throw std::runtime_error("地图过期、为空或格式无效");

        // 栅格从左下角开始，PGM 从左上角开始
        std::string pixels(g.data.size(), char(205));
        for (size_t y = 0; y < m.height; ++y) {
            for (size_t x = 0; x < m.width; ++x) {
                const int v = g.data[y * m.width + x];
                if (v >= 0) pixels[(m.height - 1 - y) * m.width + x] = v >= threshold_ ? 0 : char(254);
            }
        }
        if (!fs::create_directories(dir)) throw std::runtime_error("目录已存在，请使用新目录");
        try {
            std::ofstream out;
            out.exceptions(std::ios::badbit | std::ios::failbit);
            out.open(dir / "map.pgm", std::ios::binary);
            out << "P5\n" << m.width << " " << m.height << "\n255\n" << pixels;
            out.close();
            const auto &p = initial_->pose.position;
            out.open(dir / "map.yaml");
            out << std::setprecision(10)
                << "image: map.pgm\nmode: trinary\nresolution: " << m.resolution
                << "\norigin: [" << o.x << ", " << o.y << ", 0.0]\n"
                << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
                << "initial_pose: {frame_id: map, child_frame_id: base_link, x: " << p.x
                << ", y: " << p.y << ", yaw: " << yaw_ << "}\n";
            out.close();
        } catch (...) {
            std::error_code ec;
            fs::remove(dir / "map.yaml", ec);
            fs::remove(dir / "map.pgm", ec);
            fs::remove(dir, ec);
            throw;
        }
    }

    int64_t epoch_ = 0, location_ = 0, world_ = 0;
    int threshold_;
    double timeout_, map_timeout_, yaw_ = 0;
    Pose::ConstSharedPtr initial_;
    Grid::ConstSharedPtr grid_;
    rclcpp::Subscription<Epoch>::SharedPtr epoch_sub_;
    rclcpp::Subscription<Pose>::SharedPtr pose_sub_;
    rclcpp::Subscription<Grid>::SharedPtr grid_sub_;
    rclcpp::Subscription<Flag>::SharedPtr location_sub_, world_sub_;
    rclcpp::Service<Save>::SharedPtr service_;
};
}  // namespace world_model

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<world_model::MapSaver>());
    rclcpp::shutdown();
    return 0;
}
