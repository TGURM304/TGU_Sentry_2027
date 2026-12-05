#pragma once

#include <cstdint>

namespace host_packets {
    // 每种包使用唯一的 ID，按传输方向从对应范围选取，其余范围保留
    // 0x100–0x1FF：下位机 → 上位机；0x200–0x2FF：上位机 → 下位机
#pragma pack(push, 1)
    struct Imu {
        static constexpr std::uint16_t ID = 0x101;

        std::uint32_t timestamp{}; // 下位机状态快照时间，ms

        float accel[3]{}; // m/s²
        float gyro[3]{}; // rad/s
        float quaternion[4]{}; // w, x, y, z
    };

    struct GimbalState {
        static constexpr std::uint16_t ID = 0x102;

        std::uint32_t timestamp{}; // 下位机状态快照时间，ms

        float big_yaw_relative_angle{}; // 大 yaw 相对底盘的关节角，rad
        float small_yaw_relative_angle{}; // 小 yaw 的关节角，rad
        float pitch_relative_angle{}; // pitch 的关节角，rad
    };

    struct GimbalCommand {
        static constexpr std::uint16_t ID = 0x201;
    };

#pragma pack(pop)
}
