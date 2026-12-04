#pragma once
#include "host_comm.hpp"
#include <string>

namespace host_serial {
    using host_comm::receive;
    using host_comm::stats;

    // init、process_rx 和 close 由同一个读取线程调用，接收为非阻塞操作
    void init(const std::string &device, int baud_rate);

    bool is_open();

    bool process_rx(); // 连接断开或读到 EOF 时返回 false，再次调用 init 可重连
    void close();
}
