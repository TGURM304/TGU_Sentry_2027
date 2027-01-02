#include "host_serial.hpp"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <system_error>
#include <termios.h>
#include <unistd.h>

namespace host_comm {
    namespace {
        speed_t serial_speed(int baud) {
            switch (baud) {
                case 9600:
                    return B9600;
                case 19200:
                    return B19200;
                case 38400:
                    return B38400;
                case 57600:
                    return B57600;
                case 115200:
                    return B115200;
                case 230400:
                    return B230400;
                case 460800:
                    return B460800;
                case 921600:
                    return B921600;
                default:
                    throw std::invalid_argument("unsupported baud_rate");
            }
        }
    } // namespace

    void Serial::init(const std::string &path, int baud_rate) {
        if (is_open()) throw std::logic_error("serial input already open");
        const auto speed = serial_speed(baud_rate);
        const int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) throw std::system_error(errno, std::generic_category(), path);
        try {
            termios config{};
            if (tcgetattr(fd, &config) < 0)
                throw std::system_error(errno, std::generic_category(), "tcgetattr");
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
        receiver_.reset_session();
        port_ = fd;
        last_rx_ = std::chrono::steady_clock::now();
        idle_timeout_ =
                std::chrono::milliseconds(50 + 12000 * (max_payload + frame_overhead) / baud_rate);
    }

    void Serial::close() {
        if (is_open()) ::close(port_);
        port_ = -1;
        receiver_.reset_session();
    }

    bool Serial::send_raw(std::uint16_t id, Bytes payload) {
        std::array<std::uint8_t, max_payload + frame_overhead> frame;
        const auto size = Receiver::encode(id, payload, frame);
        if (!is_open() || size == 0) {
            receiver_.record_tx(0, false);
            return false;
        }
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds{50};
        std::size_t sent = 0;
        while (sent < size) {
            const auto count = ::write(port_, frame.data() + sent, size - sent);
            if (count > 0) {
                sent += static_cast<std::size_t>(count);
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
                            deadline - std::chrono::steady_clock::now())
                        .count();
                if (remaining > 0) {
                    pollfd wait{port_, POLLOUT, 0};
                    if (::poll(&wait, 1, static_cast<int>(remaining)) > 0 &&
                        (wait.revents & POLLOUT))
                        continue;
                }
            }
            receiver_.record_tx(0, false);
            close();
            return false;
        }
        receiver_.record_tx(size, true);
        return true;
    }

    bool Serial::process_rx() {
        if (!is_open()) return false;
        // 非阻塞读到暂时无数据为止，限制单轮工作量以免其他回调饥饿
        std::array<std::uint8_t, 1024> buffer;
        for (int batch = 0; batch < 8; ++batch) {
            const auto count = ::read(port_, buffer.data(), buffer.size());
            if (count > 0) {
                last_rx_ = std::chrono::steady_clock::now();
                receiver_.input({buffer.data(), static_cast<std::size_t>(count)});
                continue;
            }
            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                if (std::chrono::steady_clock::now() - last_rx_ >= idle_timeout_)
                    receiver_.expire_fragment();
                break;
            }
            close();
            return false;
        }
        return true;
    }
} // namespace host_comm
