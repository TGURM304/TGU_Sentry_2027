#include "host_comm.hpp"
#include "host_packets.hpp"
#include "host_serial.hpp"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

namespace {
    static_assert(sizeof(host_packets::GimbalState) == 40);
#pragma pack(push, 1)
    struct Temperature {
        static constexpr std::uint16_t ID = 0x120;
        std::uint8_t channel;
        std::int16_t samples[2];
    };

#pragma pack(pop)
    // 使用 Python binascii.crc_hqx 独立生成的固定测试数据
    constexpr std::uint8_t sample[] = {
        0xa5, 0x5a, 0x20, 0x01, 0x05, 0x00, 0x05,
        0xe0, 0xff, 0x11, 0x00, 0x66, 0xd9
    };
    constexpr std::uint8_t old_layout[] = {0xa5, 0x5a, 0x20, 0x01, 0x01, 0x00, 0x05, 0x99, 0x08};

    TEST(Receiver, RegistersNewTypeAndReadsLatestOnce) {
        host_comm::Receiver receiver;
        Temperature value{};
        EXPECT_FALSE(receiver.receive(value));
        const auto before = receiver.stats();
        receiver.input(std::span(sample).first(3));
        receiver.input(std::span(sample).subspan(3));
        receiver.input(sample);
        ASSERT_TRUE(receiver.receive(value));
        EXPECT_EQ(value.channel, 5);
        // 将紧凑数组元素复制到对齐的标量后交给 gtest
        EXPECT_EQ(+value.samples[0], -32);
        EXPECT_EQ(+value.samples[1], 17);
        EXPECT_FALSE(receiver.receive(value));
        EXPECT_EQ(receiver.stats().overwritten, before.overwritten + 1);
    }

    TEST(Receiver, DispatchesEveryFrameAcrossReadsAndSessionReset) {
        host_comm::Receiver receiver;
        int delivered = 0;
        const auto handler = [&](const Temperature &packet) {
            EXPECT_EQ(packet.channel, 5);
            ++delivered;
        };
        ASSERT_TRUE(receiver.on_packet<Temperature>(handler));
        EXPECT_FALSE(receiver.on_packet<Temperature>(handler));
        std::vector<std::uint8_t> batch;
        for (int i = 0; i < 500; ++i)
            batch.insert(batch.end(), std::begin(sample), std::end(sample));
        receiver.input(std::span(batch).first(7));
        receiver.input(std::span(batch).subspan(7));
        EXPECT_EQ(delivered, 500);
        receiver.input(std::span(sample).first(7));
        receiver.reset_session();
        receiver.input(std::span(sample).subspan(7));
        receiver.input(sample);
        EXPECT_EQ(delivered, 501);
        EXPECT_EQ(receiver.stats().received, 501u);
        EXPECT_EQ(receiver.stats().overwritten, 0u);
    }

    TEST(Receiver, SkipsWrongLengthAndRecoversAfterBadCRC) {
        host_comm::Receiver receiver;
        Temperature value{};
        receiver.receive(value);
        const auto before = receiver.stats();
        receiver.input(old_layout);
        EXPECT_FALSE(receiver.receive(value));
        auto damaged = std::to_array(sample);
        damaged.back() ^= 1;
        receiver.input(damaged);
        receiver.input(sample);
        EXPECT_TRUE(receiver.receive(value));
        EXPECT_EQ(receiver.stats().bad_length, before.bad_length + 1);
        EXPECT_EQ(receiver.stats().bad_crc, before.bad_crc + 1);
    }

    TEST(Receiver, AcceptsFirmwareImuLayout) {
        host_comm::Receiver receiver;
        host_packets::Imu value{};
        receiver.receive(value);
        constexpr std::uint8_t imu[] = {
            0xa5, 0x5a, 0x01, 0x01, 0x2c, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80,
            0x3f, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80, 0x40,
            0x00, 0x00, 0xa0, 0x40, 0x00, 0x00, 0xc0, 0x40, 0x00, 0x00, 0xe0, 0x40, 0x00,
            0x00, 0x00, 0x41, 0x00, 0x00, 0x10, 0x41, 0x00, 0x00, 0x20, 0x41, 0x25, 0xce
        };
        receiver.input(imu);
        ASSERT_TRUE(receiver.receive(value));
        EXPECT_EQ(+value.timestamp, 42u);
        EXPECT_EQ(sizeof(value), 44u);
        EXPECT_FLOAT_EQ(+value.accel[0], 1.0f);
        EXPECT_FLOAT_EQ(+value.gyro[2], 6.0f);
        EXPECT_FLOAT_EQ(+value.quaternion[0], 7.0f);
        EXPECT_FLOAT_EQ(+value.quaternion[3], 10.0f);
    }

    TEST(Receiver, ReadsSerialAndResetsSession) {
        host_comm::Receiver receiver;
        host_comm::Serial serial(receiver);
        int master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
        ASSERT_GE(master, 0);
        ASSERT_EQ(grantpt(master), 0);
        ASSERT_EQ(unlockpt(master), 0);
        ASSERT_NE(ptsname(master), nullptr);
        serial.init(ptsname(master), 115200);
        Temperature value{};
        receiver.receive(value);
        ASSERT_EQ(write(master, sample, sizeof(sample)), static_cast<ssize_t>(sizeof(sample)));
        bool received = false;
        for (int i = 0; !received && i < 50; ++i) {
            EXPECT_TRUE(serial.process_rx());
            received = receiver.receive(value);
            if (!received) usleep(1000);
        }
        EXPECT_TRUE(received);
        receiver.input(sample);
        serial.close();
        EXPECT_FALSE(receiver.receive(value));
        ::close(master);
    }

    TEST(Receiver, SendsMotionCommandFramesAndCountsFailures) {
        host_comm::Receiver receiver;
        host_comm::Serial serial(receiver);
        static_assert(sizeof(host_packets::ChassisCommand) == 18);
        int master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
        ASSERT_GE(master, 0);
        ASSERT_EQ(grantpt(master), 0);
        ASSERT_EQ(unlockpt(master), 0);
        ASSERT_NE(ptsname(master), nullptr);
        serial.init(ptsname(master), 115200);
        const auto before = receiver.stats();
        host_packets::ChassisCommand chassis{};
        chassis.sequence = 2;
        chassis.valid_for_ms = 150;
        chassis.forward_mps = 1.0f;
        chassis.left_mps = -2.0f;
        chassis.yaw_rate_radps = 3.0f;
        ASSERT_TRUE(serial.send(chassis));
        constexpr std::uint8_t chassis_expected[] = {
            0xa5, 0x5a, 0x02, 0x02, 0x12, 0x00, 0x02, 0x00, 0x00, 0x00, 0x96, 0x00, 0x00,
            0x00, 0x80, 0x3f, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x40, 0x40, 0x83, 0x6b
        };
        std::array<std::uint8_t, sizeof(chassis_expected)> chassis_actual{};
        ASSERT_EQ(::read(master, chassis_actual.data(), chassis_actual.size()),
                  static_cast<ssize_t>(chassis_actual.size()));
        EXPECT_TRUE(
            std::equal(chassis_actual.begin(), chassis_actual.end(), std::begin(chassis_expected)));
        static_assert(sizeof(host_packets::GimbalCommand) == 31);
        host_packets::GimbalCommand gimbal{};
        gimbal.sequence = 3;
        gimbal.valid_for_ms = 150;
        gimbal.flags = host_packets::GimbalCommand::FLAG_BIG_YAW_VALID |
                       host_packets::GimbalCommand::FLAG_SMALL_YAW_VALID |
                       host_packets::GimbalCommand::FLAG_PITCH_VALID |
                       host_packets::GimbalCommand::FLAG_FIRE_PERMITTED;
        gimbal.big_yaw_target_rad = 0.5f;
        gimbal.big_yaw_vel_ff_radps = 0.25f;
        gimbal.small_yaw_target_rad = 0.75f;
        gimbal.small_yaw_vel_ff_radps = -0.5f;
        gimbal.pitch_target_rad = -0.125f;
        gimbal.pitch_vel_ff_radps = 0.125f;
        ASSERT_TRUE(serial.send(gimbal));
        constexpr std::uint8_t gimbal_expected[] = {
            0xa5, 0x5a, 0x01, 0x02, 0x1f, 0x00, 0x03, 0x00, 0x00, 0x00, 0x96, 0x00, 0x0f,
            0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x80, 0x3e, 0x00, 0x00, 0x40, 0x3f,
            0x00, 0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0xbe, 0x00, 0x00, 0x00, 0x3e,
            0x92, 0x0d
        };
        std::array<std::uint8_t, sizeof(gimbal_expected)> gimbal_actual{};
        ASSERT_EQ(::read(master, gimbal_actual.data(), gimbal_actual.size()),
                  static_cast<ssize_t>(gimbal_actual.size()));
        EXPECT_TRUE(
            std::equal(gimbal_actual.begin(), gimbal_actual.end(), std::begin(gimbal_expected)));
        EXPECT_FALSE(serial.send_raw(0x101, {}));
        EXPECT_TRUE(serial.is_open());
        serial.close();
        EXPECT_FALSE(serial.send(chassis));
        EXPECT_EQ(receiver.stats().tx_failed, before.tx_failed + 2);
        ::close(master);
    }
} // namespace
