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

        // 待确认协议草案，字段为机械目标角，与空间相对角请求及下位机 IMU 姿态闭环语义尚未统一
        // 当前不由 MotionRequest 编码此报文，实际发送保持禁用
        std::uint32_t sequence{};
        std::uint16_t valid_for_ms{}; // 接收后剩余有效时间，0 预留为清除请求
        std::uint8_t valid_axes{}; // bit0 大 yaw，bit1 小 yaw，bit2 pitch

        float big_yaw_target_angle{}; // chassis_joint 关节角，rad
        float small_yaw_target_angle{}; // small_yaw_joint 关节角，rad
        float pitch_target_angle{}; // pitch_joint 关节角，rad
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

    static_assert(sizeof(GimbalCommand) == 19);
    static_assert(sizeof(ChassisCommand) == 18);
}
