#include <atomic>
#include <chrono>
#include <cstring>
#include <deque>
#include <mutex>
#include <numbers>
#include <optional>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <interfaces/msg/lio_status.hpp>
#include <interfaces/srv/save_map.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/time_synchronizer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int64.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "backend/keyframe_map.hpp"
#include "backend/loop.hpp"
#include "ros/conversion.hpp"

using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Pose = geometry_msgs::msg::PoseStamped;
using Flag = std_msgs::msg::Bool;
using Epoch = std_msgs::msg::Int64;
using Status = interfaces::msg::LioStatus;
using SaveMap = interfaces::srv::SaveMap;

class BackendNode final : public rclcpp::Node {
public:
    BackendNode() : Node("backend"),
        map_(positive("map_resolution", 0.1), declare_parameter<int>("map_min_hits", 2),
             declare_parameter<int>("map_clear_misses", 3), declare_parameter("raycast_range", 8.0),
             lidarOrigin(), declare_parameter<int>("map_stable_hits", 10),
             positive("map_temporary_timeout", 1.5)) {
        body_ = declare_parameter("imu_frame", "lidar_imu_link");
        mount_ = zlio::ros::mountingPose(
            declare_parameter<std::vector<double>>("base_from_imu.translation", {0., 0., 0.}),
            declare_parameter<std::vector<double>>("base_from_imu.rotation_xyzw", {0., 0., 0., 1.}));
        timeout_ = positive("timeout_s", 0.5);
        distance_ = positive("keyframe_distance", 0.3);
        observation_interval_ = declare_parameter("map_observation_interval", 0.5);
        if (!std::isfinite(observation_interval_) || observation_interval_ < 0)
            throw std::invalid_argument("地图观测周期不能为负或非有限值");
        loop_enabled_ = declare_parameter("loop_enabled", true);
        loop_interval_ = positive("loop_min_interval", 15.0);
        angle_ = positive("keyframe_angle", 10.0) * std::numbers::pi / 180.0;
        if (angle_ > std::numbers::pi) throw std::invalid_argument("关键帧角度不能超过 180 度");

        pose_pub_ = create_publisher<Pose>("/lio/pose", 5);
        base_pose_pub_ = create_publisher<Pose>("/lio/base_pose", 5);
        status_pub_ = create_publisher<Status>("/lio/status", 1);
        map_pub_ = create_publisher<Cloud>("/lio/map", rclcpp::QoS(1).transient_local());
        epoch_sub_ = create_subscription<Epoch>("/lio/epoch", rclcpp::QoS(1).transient_local(),
            [this](const Epoch &msg) {
                if (last_ && epoch_ != msg.data) stop("前端已重置，请重新启动建图");
                epoch_ = msg.data;
            });
        valid_sub_ = create_subscription<Flag>("/lio/valid", 1, [this](const Flag &msg) {
            heartbeat_ = msg.data ? now().nanoseconds() : 0;
            if (!msg.data) invalidate();
        });
        odom_.subscribe(this, "/lio/odometry", rclcpp::QoS(5).get_rmw_qos_profile());
        cloud_.subscribe(this, "/lio/cloud", rmw_qos_profile_sensor_data);
        sync_.connectInput(odom_, cloud_);
        sync_.registerCallback(std::bind(&BackendNode::receive, this,
                                         std::placeholders::_1, std::placeholders::_2));
        watchdog_ = create_wall_timer(50ms, [this] { report(); });

        // 地图更新和发布串行执行，保存只在提取快照时与更新互斥
        worker_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        integrate_ = create_wall_timer(20ms, [this] { integrate(); }, worker_);
        publish_ = create_wall_timer(std::chrono::duration<double>(positive("map_publish_period", 2.0)),
                                     [this] { publishMap(); }, worker_);
        writer_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        save_ = create_service<SaveMap>("/lio/save_map",
            [this](SaveMap::Request::SharedPtr request, SaveMap::Response::SharedPtr response) {
                saveMap(request->directory, *response);
            }, rclcpp::ServicesQoS(), writer_);
    }

private:
    struct Pending {
        zlio::Pose pose;
        Cloud::ConstSharedPtr cloud;
        bool keyframe;
    };

    zlio::Vec3 lidarOrigin() {
        const auto xyz = declare_parameter<std::vector<double>>("lidar_origin", {0., 0., 0.});
        if (xyz.size() != 3) throw std::invalid_argument("雷达光心需要三个坐标");
        return {xyz[0], xyz[1], xyz[2]};
    }

    double positive(const std::string &name, double fallback) {
        const double value = declare_parameter(name, fallback);
        if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(name);
        return value;
    }

    bool fresh(zlio::Time stamp) const {
        return stamp > 0 && std::abs(now().seconds() - zlio::seconds(stamp)) < timeout_;
    }

    void invalidate() {
        paired_ = false;
        std::lock_guard lock(mutex_);
        if (!tracking_) return;
        tracking_ = false;
        queue_.clear();
        anchor_ = committed_;
    }

    void stop(const char *reason) {
        std::lock_guard lock(mutex_);
        if (stopped_) return;
        stop_reason_ = reason;
        stopped_ = true;
        queue_.clear();
        RCLCPP_ERROR(get_logger(), "%s", reason);
    }

    void saveMap(const std::string &directory, SaveMap::Response &response) {
        try {
            backend::MapSnapshot snapshot;
            {
                std::lock_guard lock(map_mutex_);
                if (!map_complete_) throw std::runtime_error("上次建图更新失败，无法保存");
                snapshot = map_.snapshot();
            }
            if (snapshot.points.empty()) throw std::runtime_error("暂无稳定体素，请继续采集后再保存");
            snapshot.save(directory);
            response.success = true;
            response.message = "已保存 " + std::to_string(snapshot.points.size()) + " 个点，" +
                               std::to_string(snapshot.trajectory.size()) + " 个关键帧";
        } catch (const std::exception &error) {
            response.success = false;
            response.message = error.what();
            RCLCPP_WARN(get_logger(), "地图保存失败：%s", error.what());
        }
    }

    void receive(const Odom::ConstSharedPtr &message, const Cloud::ConstSharedPtr &cloud) {
        if (stopped_ || !epoch_ || !fresh(heartbeat_)) return;
        const auto &odom = *message;
        const auto stamp = zlio::ros::messageTime(odom.header.stamp);
        if (stamp < last_) return stop("里程计时间回退，请重新启动建图");
        if (stamp == last_) return;
        paired_ = false;
        const auto &p = odom.pose.pose.position;
        const auto &q = odom.pose.pose.orientation;
        zlio::Pose body{{q.w, q.x, q.y, q.z}, {p.x, p.y, p.z}};
        if (!fresh(stamp) || stamp < epoch_ || odom.header.frame_id != "odom" ||
            odom.child_frame_id != body_ || cloud->header.frame_id != body_ ||
            !body.position.allFinite() || !body.rotation.coeffs().allFinite() ||
            std::abs(body.rotation.norm() - 1.0) > 1e-4 || !validLayout(*cloud))
            return;

        zlio::Pose correction;
        {
            std::lock_guard lock(mutex_);
            if (stopped_) return;
            tracking_ = true;
            correction = correction_;
            const bool keyframe = !anchor_ || backend::shouldCreateKeyframe(*anchor_, body, distance_, angle_);
            const bool due = observation_interval_ > 0 &&
                             zlio::seconds(stamp - last_observation_) >= observation_interval_;
            if (keyframe || (due && queue_.empty())) {
                if (queue_.size() >= 5) return;
                queue_.push_back({body, cloud, keyframe});
                last_observation_ = stamp;
                if (keyframe) anchor_ = body;
            }
        }
        last_ = stamp;
        paired_ = true;
        // 全局位姿和 TF 使用同一版修正，不改写前端里程计
        Pose pose;
        pose.header = odom.header;
        pose.header.frame_id = "map";
        const auto position = correction.apply(body.position);
        const auto rotation = correction.rotation * body.rotation;
        pose.pose.position.x = position.x();
        pose.pose.position.y = position.y();
        pose.pose.position.z = position.z();
        pose.pose.orientation.x = rotation.x();
        pose.pose.orientation.y = rotation.y();
        pose.pose.orientation.z = rotation.z();
        pose.pose.orientation.w = rotation.w();
        geometry_msgs::msg::TransformStamped tf;
        tf.header = pose.header;
        tf.child_frame_id = "odom";
        tf.transform.translation.x = correction.position.x();
        tf.transform.translation.y = correction.position.y();
        tf.transform.translation.z = correction.position.z();
        tf.transform.rotation.x = correction.rotation.x();
        tf.transform.rotation.y = correction.rotation.y();
        tf.transform.rotation.z = correction.rotation.z();
        tf.transform.rotation.w = correction.rotation.w();
        tf_.sendTransform(tf);
        pose_pub_->publish(pose);
        pose.pose = zlio::ros::basePose(pose.pose, mount_);
        base_pose_pub_->publish(pose);
    }

    // 前端 makePointCloudMessage 固定输出单行小端浮点 XYZ
    static bool validLayout(const Cloud &cloud) {
        if (!cloud.width || cloud.height != 1 || cloud.is_bigendian || cloud.fields.size() < 3 ||
            cloud.point_step < 12 || cloud.row_step != cloud.data.size() ||
            size_t(cloud.width) * cloud.point_step != cloud.data.size()) return false;
        for (size_t i = 0; i < 3; ++i) {
            const auto &f = cloud.fields[i];
            if (f.name != std::string(1, "xyz"[i]) || f.offset != i * 4 ||
                f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count != 1) return false;
        }
        return true;
    }

    void integrate() {
        Pending frame;
        {
            std::lock_guard lock(mutex_);
            if (stopped_ || queue_.empty()) return;
            frame = std::move(queue_.front());
            queue_.pop_front();
        }
        try {
            const auto &cloud = *frame.cloud;
            backend::Keyframe key{zlio::ros::messageTime(cloud.header.stamp), frame.pose, frame.pose, {}};
            key.cloud.reserve(cloud.width);
            for (size_t i = 0; i < cloud.width; ++i) {
                Eigen::Vector3f point;
                std::memcpy(point.data(), cloud.data.data() + i * cloud.point_step, 3 * sizeof(float));
                if (point.allFinite()) key.cloud.push_back(point);
            }
            if (key.cloud.empty()) return stop("关键帧没有有效点");
            std::lock_guard map_lock(map_mutex_);
            {
                std::lock_guard lock(mutex_);
                if (stopped_ || !tracking_) return;
            }
            map_complete_ = false;
            if (!frame.keyframe) {
                map_.observe(std::move(key));
                map_complete_ = true;
                return;
            }
            key.map_pose = graph_.append(key.odom_pose);
            map_.add(std::move(key));
            if (loop_enabled_ && loops_.update(map_, graph_, loop_interval_)) {
                RCLCPP_INFO(get_logger(), "回环优化完成，关键帧 %zu，累计回环 %zu",
                            map_.size(), loops_.count());
            }
            const auto correction = graph_.mapFromOdom();
            std::lock_guard lock(mutex_);
            correction_ = correction;
            committed_ = frame.pose;
            if (!tracking_) anchor_ = committed_;
            count_ = map_.size();
            loop_count_ = loops_.count();
            map_complete_ = true;
        } catch (const std::exception &error) {
            stop(error.what());
        }
    }

    void publishMap() {
        if (stopped_ || !map_.size() || !map_pub_->get_subscription_count()) return;
        try {
            std_msgs::msg::Header header;
            header.stamp = zlio::ros::makeTimeMessage(map_.stamp());
            const auto points = map_.centroids();
            Cloud cloud;
            if (points.empty()) {
                // 尚无可显示体素或旧点全部清除时，避免在空缓冲区上构造迭代器
                cloud.header = header;
                cloud.header.frame_id = "map";
                cloud.height = 1;
                sensor_msgs::PointCloud2Modifier(cloud).setPointCloud2FieldsByString(1, "xyz");
            } else {
                cloud = zlio::ros::makePointCloudMessage(points, header, "map");
            }
            if (!stopped_) map_pub_->publish(cloud);
        } catch (const std::exception &error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "地图发布失败：%s", error.what());
        }
    }

    void report() {
        Status s;
        s.header.stamp = now();
        s.header.frame_id = "map";
        s.odometry_valid = fresh(heartbeat_);
        if (!s.odometry_valid || !fresh(last_)) invalidate();
        {
            std::lock_guard lock(mutex_);
            s.global_valid = !stopped_ && s.odometry_valid && paired_ && fresh(last_);
            s.keyframe_count = count_;
            s.loop_count = loop_count_;
            s.pending_frames = queue_.size();
            s.reason = stop_reason_;
        }
        if (!s.reason.empty()) {
            s.state = Status::INVALID;
        } else if (s.global_valid) {
            s.state = Status::MAPPING;
        } else if (!last_ && !s.odometry_valid) {
            s.state = Status::WAITING;
            s.reason = "等待前端初始化";
        } else {
            s.state = s.odometry_valid || fresh(last_) ? Status::DEGRADED : Status::INVALID;
            s.reason = s.odometry_valid ? "缺少有效同步帧或队列已满" : "前端退化或超时，暂停建图";
        }
        status_pub_->publish(s);
    }

    backend::KeyframeMap map_;
    backend::PoseGraph graph_;
    backend::LoopClosure loops_;
    bool loop_enabled_;
    double loop_interval_;
    zlio::Pose correction_, mount_;
    std::string body_, stop_reason_;
    double timeout_, distance_, angle_, observation_interval_;
    zlio::Time last_observation_ = 0;
    zlio::Time last_ = 0, epoch_ = 0, heartbeat_ = 0;
    bool paired_ = false;
    std::optional<zlio::Pose> anchor_, committed_;
    bool tracking_ = false;
    std::mutex mutex_, map_mutex_;
    bool map_complete_ = true;
    std::deque<Pending> queue_;
    std::atomic<bool> stopped_{false};
    uint32_t count_ = 0, loop_count_ = 0;
    tf2_ros::TransformBroadcaster tf_{*this};
    rclcpp::Publisher<Pose>::SharedPtr pose_pub_, base_pose_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr map_pub_;
    rclcpp::Publisher<Status>::SharedPtr status_pub_;
    rclcpp::Subscription<Epoch>::SharedPtr epoch_sub_;
    rclcpp::Subscription<Flag>::SharedPtr valid_sub_;
    message_filters::Subscriber<Odom> odom_;
    message_filters::Subscriber<Cloud> cloud_;
    message_filters::TimeSynchronizer<Odom, Cloud> sync_{5};
    rclcpp::CallbackGroup::SharedPtr worker_, writer_;
    rclcpp::Service<SaveMap>::SharedPtr save_;
    rclcpp::TimerBase::SharedPtr watchdog_, integrate_, publish_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    auto node = std::make_shared<BackendNode>();
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
}
