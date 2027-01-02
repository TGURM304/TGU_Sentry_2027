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

    // 云台三轴独立惯性闭环目标，统一在下位机 INS 惯性参考系表达（左正右负，上正下负）
    struct GimbalCommand {
        static constexpr std::uint16_t ID = 0x201;

        static constexpr std::uint8_t FLAG_BIG_YAW_VALID = 1U << 0U;
        static constexpr std::uint8_t FLAG_SMALL_YAW_VALID = 1U << 1U;
        static constexpr std::uint8_t FLAG_PITCH_VALID = 1U << 2U;
        static constexpr std::uint8_t FLAG_FIRE_PERMITTED = 1U << 3U;

        std::uint32_t sequence{}; // 递增发送序号
        std::uint16_t valid_for_ms{}; // 接收后剩余有效时间，0 清除请求及发射许可
        std::uint8_t flags{}; // 各轴有效位与发射许可标志
        float big_yaw_target_rad{}; // 大 yaw 空间惯性航向目标角，rad
        float big_yaw_vel_ff_radps{}; // 大 yaw 空间角速度前馈，rad/s
        float small_yaw_target_rad{}; // 小 yaw 空间惯性航向目标角，rad
        float small_yaw_vel_ff_radps{}; // 小 yaw 空间角速度前馈，rad/s
        float pitch_target_rad{}; // pitch 空间惯性俯仰目标角，rad
        float pitch_vel_ff_radps{}; // pitch 角速度前馈，rad/s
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
    static_assert(sizeof(GimbalCommand) == 31);
    static_assert(sizeof(ChassisCommand) == 18);
} // namespace host_packets
