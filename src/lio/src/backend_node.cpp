#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <mutex>
#include <numbers>
#include <optional>
#include <thread>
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
             positive("map_temporary_timeout", 1.5)),
        observations_(map_, declare_parameter<int>("map_stationary_frames", 24)) {
        body_ = declare_parameter("imu_frame", "lidar_imu_link");
        mount_ = zlio::ros::mountingPose(
            declare_parameter<std::vector<double>>("base_from_imu.translation", {0., 0., 0.}),
            declare_parameter<std::vector<double>>("base_from_imu.rotation_xyzw", {0., 0., 0., 1.}));
        timeout_ = positive("timeout_s", 0.5);
        distance_ = positive("keyframe_distance", 0.3);
        observation_interval_ = declare_parameter("map_observation_interval", 0.5);
        if (!std::isfinite(observation_interval_) || observation_interval_ < 0)
            throw std::invalid_argument("地图观测周期不能为负或非有限值");
        full_mapping_ = declare_parameter("full_mapping", false);
        loop_enabled_ = declare_parameter("loop_enabled", true);
        loop_interval_ = positive("loop_min_interval", 15.0);
        loop_min_travel_ = positive("loop_min_travel", 1.0);
        angle_ = positive("keyframe_angle", 10.0) * std::numbers::pi / 180.0;
        if (angle_ > std::numbers::pi) throw std::invalid_argument("关键帧角度不能超过 180 度");

        pose_pub_ = create_publisher<Pose>("/lio/pose", 5);
        base_pose_pub_ = create_publisher<Pose>("/lio/base_pose", 5);
        status_pub_ = create_publisher<Status>("/lio/status", 1);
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

        RCLCPP_INFO(get_logger(), "后端模式：%s，回环%s", full_mapping_ ? "三维建图" : "定位",
                    loop_enabled_ ? "开启" : "关闭");
        if (full_mapping_ || loop_enabled_) {
            worker_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            integrate_ = create_wall_timer(20ms, [this] { integrate(); }, worker_);
        }
        if (full_mapping_) {
            // 地图更新和发布串行执行，保存只在提取快照时与更新互斥
            map_pub_ = create_publisher<Cloud>("/lio/map", rclcpp::QoS(1).transient_local());
            publish_ = create_wall_timer(std::chrono::duration<double>(positive("map_publish_period", 2.0)),
                                         [this] { publishMap(); }, worker_);
            writer_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            save_ = create_service<SaveMap>("/lio/save_map",
                [this](SaveMap::Request::SharedPtr request, SaveMap::Response::SharedPtr response) {
                    saveMap(request->directory, *response);
                }, rclcpp::ServicesQoS(), writer_);
        }
        if (loop_enabled_)
            loop_worker_ = std::jthread([this, history = map_](std::stop_token token) mutable {
                try {
                    runLoops(history, token);
                } catch (const std::exception &error) {
                    if (!token.stop_requested())
                        RCLCPP_ERROR(get_logger(), "回环线程已停止，保留上次位姿修正：%s", error.what());
                }
            });
    }

private:
    using Clock = std::chrono::steady_clock;
    using Ms = std::chrono::duration<double, std::milli>;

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
        loop_worker_.request_stop();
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
            const bool keyframe = (full_mapping_ || loop_enabled_) &&
                                  (!anchor_ || backend::shouldCreateKeyframe(*anchor_, body, distance_, angle_));
            const bool due = full_mapping_ && observation_interval_ > 0 &&
                             zlio::seconds(stamp - last_observation_) >= observation_interval_;
            // 队列满时只跳过本次入图，定位和 TF 仍按同步帧发布
            if (keyframe && queue_.size() >= 5) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "建图队列满，跳过本次关键帧");
            } else if (keyframe || (due && queue_.empty())) {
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

    // 实时建图和重建追帧使用相同的位姿图与体素更新规则
    static void append(backend::KeyframeMap &map, backend::PoseGraph &graph,
                       backend::Keyframe frame, bool keyframe) {
        if (keyframe) {
            frame.map_pose = graph.append(frame.odom_pose);
            map.add(std::move(frame));
        } else {
            map.observe(std::move(frame));
        }
    }

    void runLoops(backend::KeyframeMap &history, std::stop_token token) {
        backend::LoopClosure loops(loop_interval_, loop_min_travel_, mount_.inverseApply(zlio::Vec3::Zero()));
        backend::PoseGraph graph;
        while (!token.stop_requested()) {
            std::unique_lock lock(map_mutex_);
            loop_ready_.wait(lock, token, [&] { return map_.size() > history.size(); });
            if (token.stop_requested() || stopped_ || !map_complete_) return;
            // 积压期间的所有回环逐条优化，只重建最终版本
            size_t target = full_mapping_ ? map_.size() : history.size() + 1;
            bool draining = target - history.size() > 1;
            const size_t before = loops.count();
            backend::LoopTiming t;
            const auto start = Clock::now();
            while (history.size() < target) {
                auto [frame, keyframe] = map_.frame(history.frameCount());
                lock.unlock();
                if (keyframe) frame.map_pose = graph.append(frame.odom_pose);
                history.record(std::move(frame), keyframe);
                if (keyframe) loops.update(history, graph, t);
                lock.lock();
                // 积压批次只追加一次边界处的新帧，避免持续运动让重建一直推迟
                if (draining && history.size() == target && loops.count() != before) {
                    loop_ready_.wait_for(lock, token, 100ms, [&] { return map_.size() > target; });
                    draining = false;
                    target = map_.size();
                }
                if (token.stop_requested() || stopped_ || !map_complete_) return;
            }
            lock.unlock();
            if (loops.count() == before) {
                RCLCPP_DEBUG(get_logger(), "关键帧 %zu，检索 %.1f ms，配准 %.1f ms，图优化 %.1f ms",
                             history.size(), t.search_ms, t.registration_ms, t.optimization_ms);
                continue;
            }

            if (!full_mapping_) {
                // 定位模式只用回环线程的位姿图，后续里程计直接沿用最新修正
                const auto correction = graph.mapFromOdom();
                {
                    std::lock_guard state_lock(mutex_);
                    if (stopped_) return;
                    correction_ = correction;
                    loop_count_ = loops.count();
                }
                RCLCPP_INFO(get_logger(),
                            "累计回环 %zu，关键帧 %zu，检索 %.1f ms，配准 %.1f ms，图优化 %.1f ms，总计 %.1f ms",
                            loops.count(), history.size(), t.search_ms, t.registration_ms, t.optimization_ms,
                            Ms(Clock::now() - start).count());
                continue;
            }

            const auto building = Clock::now();
            auto next = history.rebuilt(token);
            const auto rebuilt = Clock::now();
            backend::PoseGraph next_graph(graph);
            // 锁内只读取下一帧或切换版本，追帧计算和旧图释放都在锁外
            for (;;) {
                lock.lock();
                if (token.stop_requested() || stopped_ || !map_complete_) return;
                if (next.frameCount() == map_.frameCount()) break;
                auto [tail, is_key] = map_.frame(next.frameCount());
                lock.unlock();
                append(next, next_graph, std::move(tail), is_key);
            }
            const auto correction = next_graph.mapFromOdom();
            {
                std::lock_guard state_lock(mutex_);
                if (stopped_) return;
                std::swap(map_, next);
                std::swap(graph_, next_graph);
                correction_ = correction;
                loop_count_ = loops.count();
            }
            lock.unlock();
            const auto end = Clock::now();
            const size_t added = next.size() - history.size();
            RCLCPP_INFO(get_logger(),
                        "累计回环 %zu，本批 %zu 次，关键帧 %zu，追补 %zu 个关键帧和 %zu 个补充观测，"
                        "检索 %.1f ms，配准 %.1f ms，图优化 %.1f ms，重建 %.1f ms，"
                        "追帧切换 %.1f ms，总计 %.1f ms",
                        loops.count(), loops.count() - before, history.size(), added,
                        next.frameCount() - history.frameCount() - added, t.search_ms, t.registration_ms,
                        t.optimization_ms, Ms(rebuilt - building).count(), Ms(end - rebuilt).count(),
                        Ms(end - start).count());
        }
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
            const auto start = Clock::now();
            const auto &cloud = *frame.cloud;
            backend::Keyframe::Cloud points;
            points.reserve(cloud.width);
            for (size_t i = 0; i < cloud.width; ++i) {
                Eigen::Vector3f point;
                std::memcpy(point.data(), cloud.data.data() + i * cloud.point_step, 3 * sizeof(float));
                if (point.allFinite()) points.push_back(point);
            }
            if (points.empty()) return stop("关键帧没有有效点");
            backend::Keyframe key{zlio::ros::messageTime(cloud.header.stamp), frame.pose, frame.pose,
                                  std::move(points)};
            observation_stamp_ = key.stamp;
            if (full_mapping_ && !observations_.accept(key, frame.keyframe)) return;
            const auto decoded = Clock::now();
            std::unique_lock map_lock(map_mutex_);
            {
                std::lock_guard lock(mutex_);
                if (stopped_ || !tracking_) return;
            }
            const auto ready = Clock::now();
            map_complete_ = false;
            if (full_mapping_) append(map_, graph_, std::move(key), frame.keyframe);
            else map_.record(std::move(key), true);
            if (frame.keyframe) {
                const auto correction = full_mapping_ ? graph_.mapFromOdom() : zlio::Pose{};
                std::lock_guard lock(mutex_);
                if (full_mapping_) correction_ = correction;
                committed_ = frame.pose;
                if (!tracking_) anchor_ = committed_;
                count_ = map_.size();
            }
            map_complete_ = true;
            map_lock.unlock();
            if (frame.keyframe) loop_ready_.notify_one();
            const auto end = Clock::now();
            if (end - start >= 100ms)
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                    "实时建图慢帧：%s，解码 %.1f ms，等锁 %.1f ms，入图 %.1f ms",
                    frame.keyframe ? "关键帧" : "补充观测", Ms(decoded - start).count(),
                    Ms(ready - decoded).count(), Ms(end - ready).count());
        } catch (const std::exception &error) {
            stop(error.what());
        }
    }

    void publishMap() {
        if (stopped_ || !map_pub_->get_subscription_count()) return;
        try {
            std_msgs::msg::Header header;
            std::unique_lock lock(map_mutex_);
            if (!map_complete_ || !map_.size()) return;
            header.stamp = zlio::ros::makeTimeMessage(observation_stamp_);
            const auto points = map_.centroids(false, observation_stamp_);
            lock.unlock();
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
            s.reason = s.odometry_valid ? "缺少有效同步帧" : "前端退化或超时，暂停建图";
        }
        status_pub_->publish(s);
    }

    backend::KeyframeMap map_;
    backend::KeyframeMap::ObservationGate observations_;
    zlio::Time observation_stamp_ = 0;
    backend::PoseGraph graph_;
    bool full_mapping_, loop_enabled_;
    double loop_interval_, loop_min_travel_;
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
    std::condition_variable_any loop_ready_;
    std::jthread loop_worker_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
    auto node = std::make_shared<BackendNode>();
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
}
