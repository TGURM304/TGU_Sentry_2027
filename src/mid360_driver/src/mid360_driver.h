/**
 * This file is part of Mid-360 driver.
 * Copyright (C) 2025  Yingjie Huang
 * Licensed under the MIT License. See License.txt in the project root for license information.
 */

#pragma once

#define ASIO_NO_DEPRECATED
#include <asio.hpp>
#include <atomic>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

namespace mid360_driver {
    struct Point {
        double timestamp;
        float x, y, z;
        float intensity;
    };

    struct ImuMsg {
        double timestamp;
        float angular_velocity_x;
        float angular_velocity_y;
        float angular_velocity_z;
        float linear_acceleration_x;
        float linear_acceleration_y;
        float linear_acceleration_z;
    };

    struct IpAddressHasher {
        std::size_t operator()(const asio::ip::address &addr) const noexcept;
    };

    struct DeviceClock {
        int64_t offset = 0;
        int64_t latest = 0;
        int64_t map(int64_t device, int64_t host);
    };

    class Mid360Driver {
    private:
        // 两路接收协程运行在同一个 IO 线程，每台雷达共用一个时钟
        std::unordered_map<asio::ip::address, DeviceClock, IpAddressHasher> clocks;
        double packet_time(const asio::ip::address &ip, uint64_t stamp,
                           bool synced, int64_t span_ns = 0);
        std::atomic<bool> is_running = true;
        asio::ip::address host_ip;
        asio::ip::udp::socket receive_pointcloud_socket;
        asio::ip::udp::socket receive_imu_socket;
        std::vector<Point> points;
        std::function<void(const asio::ip::address & lidar_ip, const std::vector<Point> & points)>
        on_receive_pointcloud;
        std::function<void(const asio::ip::address & lidar_ip, const ImuMsg & imu_msg)> on_receive_imu;

    public:
        Mid360Driver(asio::io_context &io_context,
                     const asio::ip::address &host_ip,
                     const std::function<void(const asio::ip::address & lidar_ip, const std::vector<Point> & points)> &
                     on_receive_pointcloud,
                     const std::function<void(const asio::ip::address & lidar_ip, const ImuMsg & imu_msg)> &
                     on_receive_imu);

        ~Mid360Driver();

        void stop();

        asio::awaitable<void> receive_pointcloud();

        asio::awaitable<void> receive_imu();
    };
} // namespace mid360_driver
