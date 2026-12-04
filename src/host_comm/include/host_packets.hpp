#pragma once

#include <cstdint>

namespace host_packets {
    // 每种包使用唯一的 ID，按传输方向从对应范围选取，其余范围保留。
    // 0x100–0x1FF：下位机 → 上位机；0x200–0x2FF：上位机 → 下位机。
#pragma pack(push, 1)
    struct Imu {
        static constexpr std::uint16_t ID = 0x101;

        std::uint32_t timestamp{}; // 下位机状态快照时间，ms

        float raw_accel[3]{}; // m/s²
        float raw_gyro[3]{}; // rad/s
        float temperature{}; // °C
        float accel[3]{}; // m/s²
        float gyro[3]{}; // rad/s
        float quaternion[4]{}; // w, x, y, z
        float roll{}, pitch{}, yaw{}; // rad
        float yaw_total_angle{}; // rad
    };

    struct GimbalState {
        static constexpr std::uint16_t ID = 0x102;

        std::uint32_t timestamp{}; // 下位机状态快照时间，ms

        float quaternion[4]{}; // 末端 INS 姿态，w、x、y、z
        float big_yaw_angle{}; // 估计的大 yaw 平台惯性航向，rad
        float big_yaw_relative_angle{}; // 大 yaw 相对底盘的关节角，rad
        float small_yaw_relative_angle{}; // 小 yaw 校准后的关节角，rad
        float pitch_relative_angle{}; // pitch 校准后的关节角，rad
    };

    struct GimbalCommand {
        static constexpr std::uint16_t ID = 0x201;

        std::uint32_t sequence{};
        std::uint32_t reference_timestamp{}; // 对应 GimbalState.timestamp
        std::uint8_t valid_axes{}; // bit0：大 yaw，bit1：小 yaw，bit2：pitch

        float big_yaw_angle_delta{}; // 大 yaw 惯性航向运动增量，rad
        float small_yaw_target_angle{}; // 相对参考大 yaw 正前方的目标方位，rad
        float pitch_target_angle{}; // 相对参考大 yaw 水平面的目标仰角，rad
    };

#pragma pack(pop)
}
