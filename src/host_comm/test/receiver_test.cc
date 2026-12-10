#include "host_comm.hpp"
#include "host_packets.hpp"
#include "host_serial.hpp"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

namespace {
    static_assert(sizeof(host_packets::GimbalState) == 16);
#pragma pack(push, 1)
    struct Temperature {
        static constexpr std::uint16_t ID = 0x120;
        std::uint8_t channel;
        std::int16_t samples[2];
    };

    struct Duplicate {
        static constexpr std::uint16_t ID = Temperature::ID;
        std::uint8_t bytes[5];
    };
#pragma pack(pop)
    // 使用 Python binascii.crc_hqx 独立生成的固定测试数据
    constexpr std::uint8_t sample[] = {0xa5, 0x5a, 0x20, 0x01, 0x05, 0x00, 0x05, 0xe0, 0xff, 0x11, 0x00, 0x66, 0xd9};
    constexpr std::uint8_t old_layout[] = {0xa5, 0x5a, 0x20, 0x01, 0x01, 0x00, 0x05, 0x99, 0x08};

    TEST(Receiver, RegistersNewTypeAndReadsLatestOnce) {
        host_comm::reset_session();
        Temperature value{};
        EXPECT_FALSE(host_comm::receive(value));
        const auto before = host_comm::stats();
        host_comm::input(std::span(sample).first(3));
        host_comm::input(std::span(sample).subspan(3));
        host_comm::input(sample);
        Duplicate other{};
        EXPECT_FALSE(host_comm::receive(other));
        ASSERT_TRUE(host_comm::receive(value));
        EXPECT_EQ(value.channel, 5);
        // 将紧凑数组元素复制到对齐的标量后交给 gtest
        EXPECT_EQ(+value.samples[0], -32);
        EXPECT_EQ(+value.samples[1], 17);
        EXPECT_FALSE(host_comm::receive(value));
        EXPECT_EQ(host_comm::stats().overwritten, before.overwritten + 1);
        EXPECT_EQ(host_comm::stats().registration_failed, before.registration_failed + 1);
    }

    TEST(Receiver, SkipsWrongLengthAndRecoversAfterBadCRC) {
        host_comm::reset_session();
        Temperature value{};
        host_comm::receive(value);
        const auto before = host_comm::stats();
        host_comm::input(old_layout);
        EXPECT_FALSE(host_comm::receive(value));
        auto damaged = std::to_array(sample);
        damaged.back() ^= 1;
        host_comm::input(damaged);
        host_comm::input(sample);
        EXPECT_TRUE(host_comm::receive(value));
        EXPECT_EQ(host_comm::stats().bad_length, before.bad_length + 1);
        EXPECT_EQ(host_comm::stats().bad_crc, before.bad_crc + 1);
    }

    TEST(Receiver, AcceptsFirmwareImuLayout) {
        host_comm::reset_session();
        host_packets::Imu value{};
        host_comm::receive(value);
        constexpr std::uint8_t imu[] = {
            0xa5, 0x5a, 0x01, 0x01, 0x2c, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00,
            0x00, 0x40, 0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80, 0x40, 0x00, 0x00, 0xa0, 0x40, 0x00, 0x00,
            0xc0, 0x40, 0x00, 0x00, 0xe0, 0x40, 0x00, 0x00, 0x00, 0x41, 0x00, 0x00, 0x10, 0x41, 0x00, 0x00,
            0x20, 0x41, 0x25, 0xce
        };
        host_comm::input(imu);
        ASSERT_TRUE(host_comm::receive(value));
        EXPECT_EQ(+value.timestamp, 42u);
        EXPECT_EQ(sizeof(value), 44u);
        EXPECT_FLOAT_EQ(+value.accel[0], 1.0f);
        EXPECT_FLOAT_EQ(+value.gyro[2], 6.0f);
        EXPECT_FLOAT_EQ(+value.quaternion[0], 7.0f);
        EXPECT_FLOAT_EQ(+value.quaternion[3], 10.0f);
    }

    TEST(Receiver, ReadsSerialAndResetsSession) {
        int master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
        ASSERT_GE(master, 0);
        ASSERT_EQ(grantpt(master), 0);
        ASSERT_EQ(unlockpt(master), 0);
        ASSERT_NE(ptsname(master), nullptr);
        host_serial::init(ptsname(master), 115200);
        Temperature value{};
        host_serial::receive(value);
        ASSERT_EQ(write(master, sample, sizeof(sample)), static_cast<ssize_t>(sizeof(sample)));
        bool received = false;
        for (int i = 0; !received && i < 50; ++i) {
            EXPECT_TRUE(host_serial::process_rx());
            received = host_serial::receive(value);
            if (!received) usleep(1000);
        }
        EXPECT_TRUE(received);
        host_comm::input(sample);
        host_serial::close();
        EXPECT_FALSE(host_serial::receive(value));
        ::close(master);
    }

    TEST(Receiver, SendsMotionCommandFramesAndCountsFailures) {
        static_assert(sizeof(host_packets::GimbalCommand) == 19);
        static_assert(sizeof(host_packets::ChassisCommand) == 18);
        int master = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
        ASSERT_GE(master, 0);
        ASSERT_EQ(grantpt(master), 0);
        ASSERT_EQ(unlockpt(master), 0);
        ASSERT_NE(ptsname(master), nullptr);
        host_serial::init(ptsname(master), 115200);
        host_packets::GimbalCommand packet{};
        packet.sequence = 1;
        packet.valid_for_ms = 200;
        packet.valid_axes = 3;
        packet.big_yaw_target_angle = 1.0f;
        packet.small_yaw_target_angle = 2.0f;
        packet.pitch_target_angle = 3.0f;
        const auto before = host_serial::stats();
        ASSERT_TRUE(host_serial::send(packet));
        constexpr std::uint8_t expected[] = {
            0xa5, 0x5a, 0x01, 0x02, 0x13, 0x00, 0x01, 0x00,
            0x00, 0x00, 0xc8, 0x00, 0x03, 0x00, 0x00, 0x80,
            0x3f, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x40,
            0x40, 0xfd, 0x0c
        };
        std::array<std::uint8_t, sizeof(expected)> actual{};
        ASSERT_EQ(::read(master, actual.data(), actual.size()),
                  static_cast<ssize_t>(actual.size()));
        EXPECT_TRUE(std::equal(actual.begin(), actual.end(), std::begin(expected)));
        EXPECT_EQ(host_serial::stats().tx_frames, before.tx_frames + 1);
        EXPECT_EQ(host_serial::stats().tx_bytes, before.tx_bytes + sizeof(expected));
        host_packets::ChassisCommand chassis{};
        chassis.sequence = 2;
        chassis.valid_for_ms = 150;
        chassis.forward_mps = 1.0f;
        chassis.left_mps = -2.0f;
        chassis.yaw_rate_radps = 3.0f;
        ASSERT_TRUE(host_serial::send(chassis));
        constexpr std::uint8_t chassis_expected[] = {
            0xa5, 0x5a, 0x02, 0x02, 0x12, 0x00, 0x02, 0x00,
            0x00, 0x00, 0x96, 0x00, 0x00, 0x00, 0x80, 0x3f,
            0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x40, 0x40,
            0x83, 0x6b
        };
        std::array<std::uint8_t, sizeof(chassis_expected)> chassis_actual{};
        ASSERT_EQ(::read(master, chassis_actual.data(), chassis_actual.size()),
                  static_cast<ssize_t>(chassis_actual.size()));
        EXPECT_TRUE(std::equal(chassis_actual.begin(), chassis_actual.end(), std::begin(chassis_expected)));
        EXPECT_FALSE(host_serial::send_raw(0x101, {}));
        EXPECT_TRUE(host_serial::is_open());
        host_serial::close();
        EXPECT_FALSE(host_serial::send(packet));
        EXPECT_EQ(host_serial::stats().tx_failed, before.tx_failed + 2);
        ::close(master);
    }
}
