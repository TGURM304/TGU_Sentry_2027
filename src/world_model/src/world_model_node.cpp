#include "world_model/world_model.hpp"
#include "static_map.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/time_synchronizer.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int64.hpp>
#include <urdf/model.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace world_model {
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Pose = geometry_msgs::msg::PoseStamped;
using Odom = nav_msgs::msg::Odometry;
using Flag = std_msgs::msg::Bool;
using Epoch = std_msgs::msg::Int64;
using Grid = grid_map_msgs::msg::GridMap;
using Image = nav_msgs::msg::OccupancyGrid;

static Transform transform(const geometry_msgs::msg::Pose &pose) {
    const auto &p = pose.position;
    const auto &q = pose.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!(std::abs(rotation.norm() - 1) < 1e-4 && Point(p.x, p.y, p.z).allFinite()))
        throw std::invalid_argument("位姿无效");
    return Eigen::Translation3d(p.x, p.y, p.z) * rotation.normalized();
}

static void debugCloud(rclcpp::Publisher<Cloud> &pub, const std_msgs::msg::Header &header,
                       const Points &points) {
    Cloud cloud;
    cloud.header = header;
    cloud.height = 1;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    for (size_t i = 0; i < points.size(); ++i) {
        const Eigen::Vector3f xyz = points[i].cast<float>();
        std::memcpy(cloud.data.data() + i * cloud.point_step, xyz.data(), 3 * sizeof(float));
    }
    pub.publish(cloud);
}

class WorldModelNode final : public rclcpp::Node {
public:
    WorldModelNode() : Node("world_model"), sensor_(sensor()),
        model_(sensor_,
               {positive("local.map_size_m"), positive("local.resolution_m"),
                positive("local.observation_timeout_s"), 1},
               {positive("global.map_size_m"), positive("global.resolution_m"),
                positive("global.candidate_timeout_s"), declare_parameter<int64_t>("global.min_hits")}) {
        timeout_ = positive("timeout_s") * 1e9;
        if (occupied_threshold_ < 1 || occupied_threshold_ > 100)
            throw std::invalid_argument("occupied_threshold 必须在 1 到 100 之间");
        imu_frame_ = declare_parameter<std::string>("imu_frame");
        loadWheels();
        if (wheels_.empty())
            RCLCPP_WARN(get_logger(), "未获取底盘车轮几何，二维地图改用观测地面高度显示");
        local_ = publishers("~/local");
        global_ = publishers("~/global");
        if (declare_parameter("use_static", false)) {
            prior_.emplace(declare_parameter<std::string>("static_map_yaml"), AlignmentConfig{
                declare_parameter("initial_alignment.enabled", true),
                positive("initial_alignment.search_xy_m"), positive("initial_alignment.search_yaw_deg"),
                positive("initial_alignment.coarse_step_deg"), positive("initial_alignment.fine_step_deg"),
                positive("initial_alignment.min_score"), positive("initial_alignment.min_margin"),
                declare_parameter("initial_alignment.min_cells", 40),
                declare_parameter("initial_alignment.confirm_frames", 5),
                occupied_threshold_});
            static_pub_ = create_publisher<Image>("~/static/occupancy", 1);
        }
        valid_ = create_publisher<Flag>("~/valid", 1);
        ground_ = create_publisher<Cloud>("~/ground", rclcpp::SensorDataQoS());
        obstacles_ = create_publisher<Cloud>("~/obstacles", rclcpp::SensorDataQoS());
        epoch_sub_ = create_subscription<Epoch>("/lio/epoch", rclcpp::QoS(1).transient_local(),
            [this](const Epoch &msg) {
                if (epoch_ != msg.data) {
                    model_.reset();
                    clearOutputs();
                    epoch_ = msg.data;
                    anchored_ = started_ = false;
                    attempt_ = 0;
                    heartbeat_ = last_ = received_ = 0;
                }
            });
        valid_sub_ = create_subscription<Flag>("/lio/valid", 1, [this](const Flag &msg) {
            heartbeat_ = msg.data ? now().nanoseconds() : 0;
            if (!msg.data) invalidate();
        });
        cloud_.subscribe(this, "/lio/cloud", rmw_qos_profile_sensor_data);
        pose_.subscribe(this, "/lio/pose", rclcpp::QoS(5).get_rmw_qos_profile());
        odom_.subscribe(this, "/lio/odometry", rclcpp::QoS(5).get_rmw_qos_profile());
        sync_.connectInput(cloud_, pose_, odom_);
        sync_.registerCallback(std::bind(&WorldModelNode::receive, this, std::placeholders::_1,
                                         std::placeholders::_2, std::placeholders::_3));
        watchdog_ = create_wall_timer(50ms, [this] {
            if (!fresh(heartbeat_) || !fresh(last_) || !fresh(received_)) invalidate();
            Flag flag;
            flag.data = model_.local().valid();
            valid_->publish(flag);
        });
        timer_ = create_wall_timer(std::chrono::duration<double>(positive("global.publish_period_s")), [this] {
            if (dirty_ && model_.global().valid()) publish(global_, model_.global());
            dirty_ = false;
        });
    }

private:
    struct Wheel {
        Point center, axis;
        double radius, half_width;
    };

    // 独立预览的底盘关节在零位，启动时将轮子几何统一到雷达 IMU 系
    void loadWheels() {
        urdf::Model robot;
        const auto path = declare_parameter<std::string>("model_file", "");
        if (path.empty() || !robot.initFile(path)) return;
        const auto chassis = robot.getLink("chassis");
        if (!chassis || !chassis->parent_joint || chassis->parent_joint->parent_link_name != "base_link")
            return;
        auto origin = [](const urdf::Pose &pose) -> Transform {
            const auto &p = pose.position;
            const auto &q = pose.rotation;
            return Eigen::Translation3d(p.x, p.y, p.z) * Eigen::Quaterniond(q.w, q.x, q.y, q.z);
        };
        const Transform imu_from_chassis =
            sensor_.base_from_imu.inverse() * origin(chassis->parent_joint->parent_to_joint_origin_transform);
        for (const auto &visual : chassis->visual_array) {
            if (!visual->name.starts_with("wheel_") || visual->name.starts_with("wheel_mount_")) continue;
            const auto tire = std::dynamic_pointer_cast<urdf::Cylinder>(visual->geometry);
            if (!tire) continue;
            const Transform wheel = imu_from_chassis * origin(visual->origin);
            wheels_.push_back({wheel.translation(), wheel.linear().col(2), tire->radius, tire->length / 2});
        }
    }

    double displayHeight(const Transform &pose, double floor) const {
        if (wheels_.empty()) return floor - 0.01;
        double bottom = std::numeric_limits<double>::infinity();
        for (const auto &wheel : wheels_) {
            // 圆柱沿 map 竖直方向的投影由半宽和半径共同决定
            const Point axis = pose.linear() * wheel.axis;
            const double extent = wheel.half_width * std::abs(axis.z()) + wheel.radius * axis.head<2>().norm();
            bottom = std::min(bottom, (pose * wheel.center).z() - extent);
        }
        return bottom - 0.01;
    }

    struct Publishers {
        rclcpp::Publisher<Grid>::SharedPtr grid;
        rclcpp::Publisher<Image>::SharedPtr image;
    };

    Publishers publishers(const std::string &prefix) {
        return {create_publisher<Grid>(prefix + "/grid_map", 1),
                create_publisher<Image>(prefix + "/occupancy", 1)};
    }

    Sensor sensor() {
        const auto q = declare_parameter<std::vector<double>>("base_from_imu.rotation_xyzw");
        if (q.size() != 4 || !(std::abs(Eigen::Vector4d(q.data()).norm() - 1) < 1e-4))
            throw std::invalid_argument("安装外参无效");
        const Transform mount = Eigen::Translation3d(xyz("base_from_imu.translation")) *
                                 Eigen::Quaterniond(q[3], q[0], q[1], q[2]).normalized();
        return {positive("range_m"), positive("obstacle_min_m"), positive("obstacle_max_m"),
                positive("floor_timeout_s"), xyz("lidar_origin"), xyz("body_min"), xyz("body_max"), mount};
    }

    double positive(const char *name) {
        const double value = declare_parameter<double>(name);
        if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(name);
        return value;
    }

    Point xyz(const char *name) {
        const auto v = declare_parameter<std::vector<double>>(name);
        if (v.size() != 3 || !Point(v.data()).allFinite()) throw std::invalid_argument(name);
        return Point(v.data());
    }

    bool fresh(int64_t stamp) {
        const auto age = now().nanoseconds() - stamp;
        return stamp > 0 && std::abs(age) <= timeout_;
    }

    void invalidate() {
        if (!model_.local().valid()) return;
        model_.pause();
        clearOutputs(false);
    }

    void clearOutputs(bool clear_global = true) {
        if (prior_ && prior_->matcher && !anchored_) prior_->matcher->reset();
        dirty_ = false;
        valid_->publish(Flag{});
        std_msgs::msg::Header header;
        header.frame_id = "map";
        header.stamp = now();
        if (ground_->get_subscription_count()) debugCloud(*ground_, header, {});
        if (obstacles_->get_subscription_count()) debugCloud(*obstacles_, header, {});
        publish(local_, model_.local());
        if (clear_global) publish(global_, model_.global());
    }

    // 只接收 LIO 单行小端 XYZ 点云
    static Points decode(const Cloud &cloud) {
        if (!cloud.width || cloud.height != 1 || cloud.is_bigendian || cloud.fields.size() < 3 ||
            cloud.point_step < 12 || size_t(cloud.width) * cloud.point_step != cloud.data.size())
            throw std::invalid_argument("点云布局无效");
        for (size_t i = 0; i < 3; ++i) {
            const auto &f = cloud.fields[i];
            if (f.name != std::string(1, "xyz"[i]) || f.offset != 4 * i ||
                f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count != 1)
                throw std::invalid_argument("点云字段无效");
        }
        Points points;
        points.reserve(cloud.width);
        for (size_t i = 0; i < cloud.width; ++i) {
            Eigen::Vector3f xyz;
            std::memcpy(xyz.data(), cloud.data.data() + i * cloud.point_step, 3 * sizeof(float));
            points.emplace_back(xyz.cast<double>());
        }
        return points;
    }

    void receive(const Cloud::ConstSharedPtr &cloud, const Pose::ConstSharedPtr &pose,
                 const Odom::ConstSharedPtr &odom) {
        const auto stamp = rclcpp::Time(pose->header.stamp).nanoseconds();
        if (!epoch_ || stamp < epoch_ || stamp <= last_ || !fresh(heartbeat_) || !fresh(stamp)) return;
        if (cloud->header.frame_id != imu_frame_ || pose->header.frame_id != "map" ||
            odom->header.frame_id != "odom" || odom->child_frame_id != imu_frame_) return invalidate();
        last_ = stamp;
        // 与 LIO 一样允许有限时钟偏差，另按到达时间检查断流
        received_ = now().nanoseconds();
        bool realigned = false;
        try {
            const Transform global = transform(pose->pose);
            const Transform correction = global * transform(odom->pose.pose).inverse();
            auto points = decode(*cloud);
            if (prior_ && !started_) {
                prior_->begin(global * sensor_.base_from_imu.inverse());
                started_ = true;
                anchored_ = !prior_->matcher;
                if (anchored_) RCLCPP_INFO(get_logger(), "按建图起点原位同向对齐静态地图");
            }
            // 回环后用当前同步帧直接替换旧图，不在两次发布之间插入空图
            realigned = !model_.align(correction);
            if (realigned && prior_ && !anchored_ && prior_->matcher) prior_->matcher->reset();
            const auto frame = model_.update(stamp, global, std::move(points));
            if (!frame) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "等待可靠地面或有效局部观测");
                return realigned ? clearOutputs() : invalidate();
            }
            display_z_ = displayHeight(global, frame->floor);
            floor_z_ = frame->floor;
            publish(local_, model_.local());
            dirty_ = model_.global().valid();
            if (realigned) {
                publish(global_, model_.global());
                dirty_ = false;
            }
            if (!model_.global().valid())
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "超出全局地图范围，仅更新局部地图");
            if (ground_->get_subscription_count()) debugCloud(*ground_, pose->header, frame->ground);
            if (obstacles_->get_subscription_count()) debugCloud(*obstacles_, pose->header, frame->obstacles);
        } catch (const std::invalid_argument &error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "%s", error.what());
            if (realigned) clearOutputs();
            else invalidate();
        }
    }

    void publish(const Publishers &out, const Occupancy &map) {
        const bool send_static = &map == &model_.global() && prior_ && anchored_ && map.valid() &&
                                 static_pub_->get_subscription_count();
        const bool calibrate = prior_ && started_ && !anchored_ && &map == &model_.local() &&
                               map.valid() && last_ - attempt_ >= 300000000;
        if (!out.grid->get_subscription_count() && !out.image->get_subscription_count() &&
            !send_static && !calibrate) return;
        const auto view = map.snapshot();
        const auto stamp = view->valid ? rclcpp::Time(view->map.getTimestamp()) : now();
        if (out.grid->get_subscription_count()) {
            auto msg = grid_map::GridMapRosConverter::toMessage(view->map);
            msg->header.stamp = stamp;
            // 地图中心标注观测地面，elevation 和 surface_z 已是 map 系绝对高度
            msg->info.pose.position.z = floor_z_;
            out.grid->publish(std::move(msg));
        }
        if (out.image->get_subscription_count() || send_static || calibrate) {
            Image msg;
            grid_map::GridMapRosConverter::toOccupancyGrid(view->map, "occupancy", 0, 1, msg);
            msg.header.stamp = stamp;
            msg.info.origin.position.z = display_z_;
            if (calibrate) {
                attempt_ = last_;
                anchored_ = prior_->calibrate(msg);
                const auto &match = *prior_->matcher;
                if (anchored_)
                    RCLCPP_INFO(get_logger(), "二维地图校准成功，起点修正 x=%.3f m y=%.3f m yaw=%.2f deg",
                                match.shift.x, match.shift.y, match.yaw * 180 / std::numbers::pi);
                else
                    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                        "二维地图校准中: %s，得分 %.3f，连续确认 %ld 次",
                        match.reason, match.score_value, static_cast<long>(match.confirmations()));
            }
            if (send_static) {
                prior_->project(msg.info);
                prior_->grid.header = msg.header;
                static_pub_->publish(prior_->grid);
            }
            if (out.image->get_subscription_count()) {
                // 仅对外发布三值图，校准和 GridMap 保留原始概率
                for (auto &v : msg.data)
                    if (v >= 0) v = v >= occupied_threshold_ ? 100 : 0;
                out.image->publish(msg);
            }
        }
    }

    const Sensor sensor_;
    std::vector<Wheel> wheels_;
    double display_z_ = 0, floor_z_ = 0;
    WorldModel model_;
    const int occupied_threshold_ = declare_parameter("occupied_threshold", 50);
    Publishers local_, global_;
    std::optional<StaticMap> prior_;
    bool anchored_ = false, started_ = false;
    int64_t attempt_ = 0;
    rclcpp::Publisher<Image>::SharedPtr static_pub_;
    std::string imu_frame_;
    double timeout_;
    int64_t epoch_ = 0, heartbeat_ = 0, last_ = 0, received_ = 0;
    bool dirty_ = false;
    rclcpp::Publisher<Cloud>::SharedPtr ground_, obstacles_;
    rclcpp::Publisher<Flag>::SharedPtr valid_;
    rclcpp::Subscription<Epoch>::SharedPtr epoch_sub_;
    rclcpp::Subscription<Flag>::SharedPtr valid_sub_;
    message_filters::Subscriber<Cloud> cloud_;
    message_filters::Subscriber<Pose> pose_;
    message_filters::Subscriber<Odom> odom_;
    message_filters::TimeSynchronizer<Cloud, Pose, Odom> sync_{8};
    rclcpp::TimerBase::SharedPtr timer_, watchdog_;
};
}  // namespace world_model

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<world_model::WorldModelNode>());
    rclcpp::shutdown();
    return 0;
}
