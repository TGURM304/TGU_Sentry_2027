#pragma once
#include "host_comm.hpp"
#include <string>

namespace host_serial {
    using host_comm::receive;
    using host_comm::stats;

    // One reader owns init, process_rx, and close. Input is nonblocking.
    void init(const std::string &device, int baud_rate);

    bool is_open();

    bool process_rx(); // false on EOF/disconnect; init again to reopen.
    void close();
}
