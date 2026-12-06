#pragma once
#include "host_comm.hpp"
#include <string>
#include <span>

namespace host_serial {
    using host_comm::receive;
    using host_comm::stats;

    // init、process_rx、send_raw 和 close 由同一个节点线程调用
    void init(const std::string &device, int baud_rate);

    bool is_open();

    bool process_rx(); // 连接断开或读到 EOF 时返回 false，再次调用 init 可重连
    void close();

    // 完整发送一帧，失败时关闭会话，后续由调用方重连
    bool send_raw(std::uint16_t id, host_comm::bytes payload);

    template<typename T>
    bool send(const T &packet) {
        host_comm::detail::check_packet<T>();
        static_assert(T::ID >= 0x200 && T::ID <= 0x2ff, "expected host command ID");
        return send_raw(T::ID, {reinterpret_cast<const std::uint8_t *>(&packet), sizeof(T)});
    }
}
