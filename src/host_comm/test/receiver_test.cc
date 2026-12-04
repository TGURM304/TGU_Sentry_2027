#include "host_comm.hpp"
#include "host_packets.hpp"
#include "host_serial.hpp"
#include <gtest/gtest.h>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

namespace {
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
    // Fixed test vectors generated independently with Python binascii.crc_hqx.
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
        // Copy packed array elements to aligned scalars for gtest.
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
            0xa5, 0x5a, 0x01, 0x01, 0x58, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00, 0x00, 0x40,
            0x00, 0x00, 0x40, 0x40, 0x00, 0x00, 0x80, 0x40, 0x00, 0x00, 0xa0, 0x40, 0x00, 0x00, 0xc0, 0x40, 0x00, 0x00,
            0xe0, 0x40, 0x00, 0x00, 0x00, 0x41, 0x00, 0x00, 0x10, 0x41, 0x00, 0x00, 0x20, 0x41, 0x00, 0x00, 0x30, 0x41,
            0x00, 0x00, 0x40, 0x41, 0x00, 0x00, 0x50, 0x41, 0x00, 0x00, 0x60, 0x41, 0x00, 0x00, 0x70, 0x41, 0x00, 0x00,
            0x80, 0x41, 0x00, 0x00, 0x88, 0x41, 0x00, 0x00, 0x90, 0x41, 0x00, 0x00, 0x98, 0x41, 0x00, 0x00, 0xa0, 0x41,
            0x00, 0x00, 0xa8, 0x41, 0x7e, 0x61
        };
        host_comm::input(imu);
        ASSERT_TRUE(host_comm::receive(value));
        EXPECT_EQ(+value.timestamp, 42u);
        EXPECT_FLOAT_EQ(value.yaw_total_angle, 21.0f);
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
}
