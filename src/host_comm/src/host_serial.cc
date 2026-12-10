#include "host_serial.hpp"
#include <chrono>
#include <array>
#include <poll.h>
#include <termios.h>
#include <cerrno>
#include <fcntl.h>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace host_serial {
    namespace {
        int port = -1;
        using clock_type = std::chrono::steady_clock;
        clock_type::time_point last_rx;
        std::chrono::milliseconds idle_timeout;

        speed_t serial_speed(int baud) {
            switch (baud) {
                case 9600: return B9600;
                case 19200: return B19200;
                case 38400: return B38400;
                case 57600: return B57600;
                case 115200: return B115200;
                case 230400: return B230400;
                case 460800: return B460800;
                case 921600: return B921600;
                default: throw std::invalid_argument("unsupported baud_rate");
            }
        }
    } // namespace

    bool is_open() {
        return port >= 0;
    }

    void init(const std::string &path, int baud_rate) {
        if (port >= 0) throw std::logic_error("serial input already open");
        const auto speed = serial_speed(baud_rate);
        const int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) throw std::system_error(errno, std::generic_category(), path);
        try {
            termios config{};
            if (tcgetattr(fd, &config) < 0) throw std::system_error(errno, std::generic_category(), "tcgetattr");
            cfmakeraw(&config);
            config.c_cflag |= CLOCAL | CREAD;
            config.c_cflag &= ~(CSTOPB | CRTSCTS);
            config.c_cc[VMIN] = 1;
            config.c_cc[VTIME] = 0;
            if (cfsetspeed(&config, speed) < 0 || tcsetattr(fd, TCSANOW, &config) < 0)
                throw std::system_error(errno, std::generic_category(), "configure serial port");
        } catch (...) {
            ::close(fd);
            throw;
        }
        host_comm::reset_session();
        port = fd;
        last_rx = clock_type::now();
        idle_timeout = std::chrono::milliseconds(50 + 12000 * (host_comm::detail::max_payload + 8) / baud_rate);
    }

    void close() {
        if (port >= 0) ::close(port);
        port = -1;
        host_comm::reset_session();
    }

    bool send_raw(std::uint16_t id, host_comm::bytes payload) {
        std::array<std::uint8_t, host_comm::detail::max_payload + 8> frame;
        const auto size = host_comm::detail::encode(id, payload, frame);
        if (port < 0 || size == 0) {
            host_comm::detail::record_tx(0, false);
            return false;
        }
        const auto deadline = clock_type::now() + std::chrono::milliseconds{50};
        std::size_t sent = 0;
        while (sent < size) {
            const auto count = ::write(port, frame.data() + sent, size - sent);
            if (count > 0) {
                sent += static_cast<std::size_t>(count);
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                    deadline - clock_type::now()).count();
                if (remaining > 0) {
                    pollfd wait{port, POLLOUT, 0};
                    if (::poll(&wait, 1, static_cast<int>(remaining)) > 0 &&
                        (wait.revents & POLLOUT))
                        continue;
                }
            }
            host_comm::detail::record_tx(0, false);
            close();
            return false;
        }
        host_comm::detail::record_tx(size, true);
        return true;
    }

    bool process_rx() {
        if (port < 0) return false;
        std::array<std::uint8_t, 1024> buffer;
        auto n = ::read(port, buffer.data(), buffer.size());
        if (n > 0) {
            last_rx = clock_type::now();
            host_comm::input({buffer.data(), static_cast<std::size_t>(n)});
            return true;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if (clock_type::now() - last_rx >= idle_timeout) host_comm::expire_fragment();
            return true;
        }
        close();
        return false;
    }
} // namespace host_serial
