#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "host_comm.hpp"

namespace host_comm {
    class Serial {
    public:
        explicit Serial(Receiver &receiver) : receiver_(receiver) {
        }

        ~Serial() {
            close();
        }

        Serial(const Serial &) = delete;

        Serial &operator=(const Serial &) = delete;

        void init(const std::string &device, int baud_rate);

        void close();

        bool is_open() const {
            return port_ >= 0;
        }

        bool process_rx();

        bool send_raw(std::uint16_t id, Bytes payload);

        template<typename T>
        bool send(const T &packet) {
            check_packet<T>();
            static_assert(T::ID >= 0x200 && T::ID <= 0x2ff);
            return send_raw(T::ID, {reinterpret_cast<const std::uint8_t *>(&packet), sizeof(T)});
        }

    private:
        Receiver &receiver_;
        int port_ = -1;
        std::chrono::steady_clock::time_point last_rx_{};
        std::chrono::milliseconds idle_timeout_{};
    };
} // namespace host_comm
