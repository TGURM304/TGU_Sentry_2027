#include <chrono>
#include <cmath>
#include <memory>
#include <set>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int64.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#include "ros/conversion.hpp"
#include "ros/localization.hpp"
#include "zlio/odometry.hpp"

using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Imu = sensor_msgs::msg::Imu;
using Odom = nav_msgs::msg::Odometry;
using Flag = std_msgs::msg::Bool;
using Transform = geometry_msgs::msg::TransformStamped;

class LioNode final : public rclcpp::Node {
public:
    LioNode() : Node("lio") {
        config_ = zlio::loadConfig(declare_parameter<std::string>("config_file", ""));
        timeout_ = declare_parameter("timeout_s", 0.5);
        const double delay = declare_parameter("imu_delay_ms", 0.0);
        if (!std::isfinite(delay) || std::abs(delay) > 100.)
            throw std::invalid_argument("imu_delay_ms must be in [-100, 100]");
        imu_delay_ = std::llround(delay * 1e6);
        resolution_ = declare_parameter("cloud_resolution", 0.1);
        if (!std::isfinite(timeout_) || timeout_ <= 0 ||
            !std::isfinite(resolution_) || resolution_ < 0.0001)
            throw std::invalid_argument("Invalid timeout or cloud resolution");
        frames_.body = declare_parameter("imu_frame", "lidar_imu_link");
        lidar_frame_ = declare_parameter("lidar_frame", "lidar_link");
        base_frame_ = declare_parameter("base_frame_id", "base_link");
        const std::set<std::string> ids{"map", frames_.world, base_frame_, frames_.body, lidar_frame_};
        if (ids.size() != 5 || ids.contains("") || base_frame_.front() == '/')
            throw std::invalid_argument("invalid or duplicate LIO frame IDs");
        mount_ = zlio::ros::mountingPose(
            declare_parameter<std::vector<double>>("base_from_imu.translation", {0., 0., 0.}),
            declare_parameter<std::vector<double>>("base_from_imu.rotation_xyzw", {0., 0., 0., 1.}));
        localization_ = std::make_unique<zlio::ros::Localization>(
            *this, base_frame_, std::chrono::ceil<std::chrono::milliseconds>(std::chrono::duration<double>(timeout_)));
        epoch_pub_ = create_publisher<std_msgs::msg::Int64>("~/epoch", rclcpp::QoS(1).transient_local());
        reset();
        publishExtrinsic(base_frame_, frames_.body, mount_);
        publishExtrinsic(frames_.body, lidar_frame_, config_.body_from_lidar);
        odom_pub_ = create_publisher<Odom>("~/odometry", 5);
        base_odom_pub_ = create_publisher<Odom>("~/base_odometry", 5);
        cloud_pub_ = create_publisher<Cloud>("~/cloud", rclcpp::SensorDataQoS());
        valid_pub_ = create_publisher<Flag>("~/valid", 1);
        imu_sub_ = create_subscription<Imu>(
            declare_parameter("imu_topic", "/livox/imu"), rclcpp::SensorDataQoS().keep_last(500),
            [this](const Imu &msg) {
                receive(msg.header, frames_.body, [&] {
                    const auto &w = msg.angular_velocity;
                    const auto &a = msg.linear_acceleration;
                    odometry_->addImu({
                        zlio::ros::messageTime(msg.header.stamp) - imu_delay_,
                        {w.x, w.y, w.z}, {a.x, a.y, a.z}
                    });
                });
            });
        cloud_sub_ = create_subscription<Cloud>(
            declare_parameter("lidar_topic", "/livox/lidar"), rclcpp::SensorDataQoS().keep_last(25),
            [this](const Cloud &msg) {
                receive(msg.header, lidar_frame_, [&] { odometry_->addScan(decoder_.decode(msg)); });
            });
        watchdog_ = create_wall_timer(50ms, [this] { report(); });
    }

private:
    void reset() {
        last_stamp_ = 0;
        // 以本次前端重建时刻标识里程计原点，防止后端拼接不同会话
        std_msgs::msg::Int64 epoch;
        epoch.data = now().nanoseconds();
        epoch_pub_->publish(epoch);
        odometry_ = std::make_unique<zlio::Odometry>(config_);
        odometry_->setOutputResolution(resolution_);
    }

    void publishExtrinsic(const std::string &parent, const std::string &child, const zlio::Pose &pose) {
        Transform tf;
        tf.header.stamp = now();
        tf.header.frame_id = parent;
        tf.child_frame_id = child;
        auto &p = tf.transform.translation;
        p.x = pose.position.x();
        p.y = pose.position.y();
        p.z = pose.position.z();
        auto &q = tf.transform.rotation;
        q.x = pose.rotation.x();
        q.y = pose.rotation.y();
        q.z = pose.rotation.z();
        q.w = pose.rotation.w();
        fixed_tf_.sendTransform(tf);
    }

    bool fresh(zlio::Time stamp) const {
        return stamp > 0 && std::abs(now().seconds() - stamp * 1e-9) < timeout_;
    }

    void report() {
        Flag flag;
        flag.data = !odometry_->degraded() && fresh(last_stamp_);
        valid_pub_->publish(flag);
        localization_->updateFrontend(flag.data);
    }

    template<class Add>
    void receive(const std_msgs::msg::Header &header, const std::string &frame, Add add) {
        try {
            if (header.frame_id != frame)
                throw std::runtime_error("Unexpected sensor frame: " + header.frame_id);
            // 初始化期间允许处理积压的原始测量，输出仍按实时阈值检查
            const double age = now().seconds() - zlio::ros::messageTime(header.stamp) * 1e-9;
            if (age < -timeout_ || age > std::max(2.5, timeout_))
                throw std::runtime_error(frame + " timestamp age (s): " + std::to_string(age));
            const bool ready = odometry_->initialized();
            add();
            if (!ready && odometry_->initialized())
                RCLCPP_INFO(get_logger(), "ZLIO initialized");
            else if (!ready && frame == lidar_frame_)
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, "ZLIO: %s",
                                     odometry_->initializationStatus().reason.c_str());
            // 由核心判断 IMU 是否已覆盖整段点云
            const bool was_degraded = odometry_->degraded();
            const auto frames = odometry_->processAvailable(false, now().nanoseconds() -
                                                                  zlio::nanoseconds(timeout_));
            for (const auto &f : frames)
                RCLCPP_DEBUG(get_logger(), "tracking %.6f %.4f %.6f %.6f %zu %d",
                             zlio::seconds(f.estimate.state.time), f.angular_velocity.norm(),
                             f.rotation_correction, f.plane_rms, f.matches, int(f.lidar_updated));
            if (odometry_->degraded()) {
                last_stamp_ = 0;
                if (!was_degraded) {
                    report();
                    RCLCPP_WARN(get_logger(), "激光观测退化：%s，冻结地图并等待连续匹配",
                                odometry_->failure());
                }
                return;
            }
            if (was_degraded) RCLCPP_INFO(get_logger(), "连续匹配通过，恢复激光里程计");
            for (const auto &result: frames) {
                if (!result.lidar_updated || !fresh(result.estimate.state.time)) {
                    last_stamp_ = 0;
                    report();
                    continue;
                }
                auto odom = zlio::ros::makeOdometryMessage(
                    result.estimate, result.angular_velocity, frames_, config_.noise.gyro_sample_variance);
                odom_pub_->publish(odom);
                const auto base = zlio::ros::baseOdometry(odom, mount_, base_frame_);
                base_odom_pub_->publish(base);
                localization_->updateOdometry(base);
                if (cloud_pub_->get_subscription_count())
                    cloud_pub_->publish(zlio::ros::makePointCloudMessage(
                        result.cloud, odom.header, frames_.body));
                Transform tf;
                tf.header = odom.header;
                tf.child_frame_id = base_frame_;
                tf.transform.translation.x = base.pose.pose.position.x;
                tf.transform.translation.y = base.pose.pose.position.y;
                tf.transform.translation.z = base.pose.pose.position.z;
                tf.transform.rotation = base.pose.pose.orientation;
                dynamic_tf_.sendTransform(tf);
                last_stamp_ = result.estimate.state.time;
            }
        } catch (const std::exception &error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
            reset();
            report();
        }
    }

    std::unique_ptr<zlio::ros::Localization> localization_;
    zlio::Config config_;
    std::unique_ptr<zlio::Odometry> odometry_;
    // MID-360 驱动逐点时间为绝对秒，加速度已经换算为米每二次方秒
    zlio::ros::PointCloudDecoder decoder_{{"timestamp", 1.0, true}};
    zlio::ros::OutputFrames frames_;
    std::string lidar_frame_, base_frame_;
    zlio::Pose mount_;
    double timeout_, resolution_;
    zlio::Time last_stamp_ = 0;
    zlio::Time imu_delay_ = 0;
    tf2_ros::TransformBroadcaster dynamic_tf_{*this};
    tf2_ros::StaticTransformBroadcaster fixed_tf_{*this};
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
    rclcpp::Publisher<Odom>::SharedPtr odom_pub_, base_odom_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
    rclcpp::Publisher<Flag>::SharedPtr valid_pub_;
    rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr epoch_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LioNode>());
    rclcpp::shutdown();
}
