#pragma once
#include <array>
#include <span>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include <typeinfo>

namespace host_comm {
    using bytes = std::span<const std::uint8_t>;

    struct counters {
        std::uint64_t received{}, overwritten{}, unknown_id{}, bad_length{}, bad_crc{};
        std::uint64_t incomplete{}, registration_failed{}, rx_bytes{};
        std::uint64_t tx_frames{}, tx_bytes{}, tx_failed{};
    };

    namespace detail {
        inline constexpr std::size_t max_payload = 256;
        // 聚合初始化逐一访问标量成员，包含 C 数组元素
        // 累加线上字段宽度，检查不支持的尾部字段和内存填充
        struct scalar {
            std::size_t *width;

            template<typename U>
                requires ((std::is_integral_v<U> && !std::is_same_v<U, bool>) ||
                          std::is_same_v<U, float> || std::is_same_v<U, double>)
            constexpr operator U() const {
                *width += sizeof(U);
                return U{};
            }
        };

        template<typename T, std::size_t... I>
        consteval bool fits(std::index_sequence<I...>) {
            return requires { T{(static_cast<void>(I), scalar{})...}; };
        }

        template<typename T, std::size_t Low, std::size_t High>
        consteval std::size_t scalar_count() {
            if constexpr (Low == High) return Low;
            else {
                constexpr auto mid = (Low + High + 1) / 2;
                if constexpr (fits<T>(std::make_index_sequence < mid > {
                }))
                return scalar_count<T, mid, High>();
                else return scalar_count<T, Low, mid - 1>();
            }
        }

        template<typename T, std::size_t... I>
        consteval bool wire_layout(std::index_sequence<I...>) {
            std::size_t width{};
            [[maybe_unused]] T probe{(static_cast<void>(I), scalar{&width})...};
            // 常量求值同时拒绝指针、联合体和引用子对象
            constexpr auto repr = std::bit_cast<std::array<std::uint8_t, sizeof(T)> >(T{});
            return width == repr.size();
        }

        template<typename T>
        consteval void check_packet() {
            static_assert(std::endian::native == std::endian::little);
            static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == 4);
            static_assert(std::numeric_limits<double>::is_iec559 && sizeof(double) == 8);
            static_assert(std::is_same_v<decltype(T::ID), const std::uint16_t>);
            static_assert(std::is_aggregate_v<T> && std::is_standard_layout_v<T> &&
                          std::is_trivially_copyable_v<T> && std::is_trivially_copy_assignable_v<T>);
            static_assert(alignof(T) == 1 && sizeof(T) <= max_payload);
            static_assert(wire_layout<T>(std::make_index_sequence < scalar_count<T, 0, sizeof(T)>() >
            {
            }),
            "use packed fixed-width numeric fields or arrays");
        }

        bool read(std::uint16_t id, const std::type_info &type, void *out, std::size_t size);

        std::size_t encode(std::uint16_t id, bytes payload,
                           std::array<std::uint8_t, max_payload + 8> &frame);

        void record_tx(std::size_t frame_size, bool sent);
    }

    // 首次读取登记类型，后续读取返回最新的未读数据包
    template<typename T>
    bool receive(T &packet) {
        detail::check_packet<T>();
        static_assert(T::ID >= 0x100 && T::ID <= 0x1ff, "expected MCU telemetry ID");
        return detail::read(T::ID, typeid(T), &packet, sizeof(T));
    }

    // 每个会话对应一条字节流，重连时保留类型登记
    void input(bytes data);

    void expire_fragment();

    void reset_session();

    counters stats();
}
