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

        float big_yaw_relative_angle{}; // 大 yaw 相对底盘的连续角度，rad
        float small_yaw_relative_angle{}; // 小 yaw 相对大 yaw 的角度，rad
        float pitch_relative_angle{}; // pitch 相对小 yaw 的角度，rad

        float big_yaw_velocity{}; // rad/s
        float small_yaw_velocity{}; // rad/s
        float pitch_velocity{}; // rad/s

        float big_yaw_torque{}; // N·m
        float small_yaw_torque{}; // GM6020 由电流估算，N·m
        float pitch_torque{}; // N·m
    };

    // 云台角度统一在 imu_reference 表达
    struct GimbalCommand {
        static constexpr std::uint16_t ID = 0x201;

        static constexpr std::uint8_t FLAG_YAW_VALID = 1U << 0U;
        static constexpr std::uint8_t FLAG_PITCH_VALID = 1U << 1U;
        static constexpr std::uint8_t FLAG_FIRE_PERMITTED = 1U << 2U;
        static constexpr std::uint8_t FLAG_REFERENCE_ATTITUDE_VALID = 1U << 3U;

        std::uint32_t sequence{};
        std::uint32_t reference_timestamp_ms{}; // 参考采样时间戳，ms（低 32 位）
        std::uint16_t valid_for_ms{}; // 接收后剩余有效时间，0 清除请求及发射许可
        std::uint8_t flags{}; // 有效位与发射许可标志
        float yaw_delta_rad{}; // 相对参考时刻的 yaw 误差角，向左为正，rad
        float pitch_delta_rad{}; // 相对参考时刻的 pitch 误差角，向上为正，rad
        float reference_yaw_rad{}; // 参考时刻枪口在参考系中的 yaw，rad
        float reference_pitch_rad{}; // 参考时刻枪口在参考系中的 pitch，rad
    };

    struct ChassisCommand {
        static constexpr std::uint16_t ID = 0x202;

        std::uint32_t sequence{};
        std::uint16_t valid_for_ms{}; // 接收后剩余有效时间，0 预留为清除请求
        float forward_mps{}; // base_link 的 X 向前，m/s
        float left_mps{}; // base_link 的 Y 向左，m/s
        float yaw_rate_radps{}; // 绕 base_link 的 Z 轴，rad/s
    };

#pragma pack(pop)

    static_assert(sizeof(Imu) == 44);
    static_assert(sizeof(GimbalState) == 40);
    static_assert(sizeof(GimbalCommand) == 27);
    static_assert(sizeof(ChassisCommand) == 18);
} // namespace host_packets
