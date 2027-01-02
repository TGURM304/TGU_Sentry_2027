#pragma once

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

namespace host_comm {
    using Bytes = std::span<const std::uint8_t>;
    inline constexpr std::size_t max_payload = 256;
    inline constexpr std::size_t frame_overhead = 8;

    struct Counters {
        std::uint64_t received{}, overwritten{}, unknown_id{}, bad_length{}, bad_crc{};
        std::uint64_t incomplete{}, registration_failed{}, rx_bytes{};
        std::uint64_t tx_frames{}, tx_bytes{}, tx_failed{};
    };

    template<typename T>
    constexpr void check_packet() {
        static_assert(std::endian::native == std::endian::little);
        static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == 4);
        static_assert(std::is_same_v<decltype(T::ID), const std::uint16_t>);
        static_assert(std::is_standard_layout_v<T> && std::is_trivially_copyable_v<T>);
        static_assert(alignof(T) == 1 && sizeof(T) <= max_payload);
    }

    // 同一节点线程调用，报文 ID 与长度在注册时确定
    class Receiver {
    public:
        // 兼容只关心最新值的轮询调用，同一 ID 不可混用两种模式
        template<typename T>
        bool receive(T &packet) {
            check_packet<T>();
            static_assert(T::ID >= 0x100 && T::ID <= 0x1ff);
            return read(T::ID, &packet, sizeof(T));
        }

        // 每帧校验通过后按线序同步调用，回调内不可重入解析器
        template<typename T, typename Handler>
        bool on_packet(Handler handler) {
            check_packet<T>();
            static_assert(T::ID >= 0x100 && T::ID <= 0x1ff);
            auto [it, inserted] = slots_.try_emplace(T::ID, sizeof(T));
            if (!inserted) {
                ++counters_.registration_failed;
                return false;
            }
            it->second.dispatch = [handler = std::move(handler)](const std::uint8_t *data) {
                T packet{};
                std::memcpy(&packet, data, sizeof(T));
                handler(packet);
            };
            return true;
        }

        void input(Bytes data);

        void expire_fragment();

        void reset_session();

        Counters stats() const {
            return counters_;
        }

        void record_tx(std::size_t frame_size, bool sent);

        static std::size_t encode(std::uint16_t id, Bytes payload,
                                  std::array<std::uint8_t, max_payload + frame_overhead> &frame);

    private:
        struct Slot {
            explicit Slot(std::size_t size) : data(size) {}
            std::vector<std::uint8_t> data;
            std::function<void(const std::uint8_t *)> dispatch;
            bool fresh = false;
        };

        bool read(std::uint16_t id, void *out, std::size_t size);

        void scan(bool expired);

        std::map<std::uint16_t, Slot> slots_;
        std::vector<std::uint8_t> buffer_;
        Counters counters_;
    };
} // namespace host_comm
