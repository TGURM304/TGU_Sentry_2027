#include "ros/localization.hpp"

// 测试时通过话题注入前端数据，替代实际雷达和里程计算法
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("lio");
    zlio::ros::Localization localization(*node, "base_link", std::chrono::milliseconds(500));
    bool valid = false;
    auto flag = node->create_subscription<std_msgs::msg::Bool>("~/valid", 1,
        [&](const std_msgs::msg::Bool &m) {
            valid = m.data;
            localization.updateFrontend(valid);
        });
    auto odom = node->create_subscription<nav_msgs::msg::Odometry>("~/base_odometry", 5,
        [&](const nav_msgs::msg::Odometry &m) { localization.updateOdometry(m); });
    auto timer = node->create_wall_timer(std::chrono::milliseconds(50), [&] { localization.updateFrontend(valid); });
    rclcpp::spin(node);
    rclcpp::shutdown();
}
