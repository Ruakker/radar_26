#include "referee_comm/serial_port.hpp"

#include <rclcpp/rclcpp.hpp>

#include <array>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace {
constexpr size_t kReadChunkSize = 512;
}

SerialPort::SerialPort(std::string port, int baud_rate, rclcpp::Logger logger)
    : port_(std::move(port)), baud_rate_(baud_rate), logger_(logger) {}

SerialPort::~SerialPort() {
    stop();
}

bool SerialPort::start(DataCallback cb) {
    if (!open_port()) {
        return false;
    }
    callback_ = std::move(cb);
    running_.store(true);
    thread_ = std::thread(&SerialPort::receive_loop, this);
    RCLCPP_INFO(logger_, "Serial receiver started on %s", port_.c_str());
    return true;
}

void SerialPort::stop() {
    running_.store(false);
    if (thread_.joinable()) {
        thread_.join();
    }
    close_port();
}

bool SerialPort::write(const uint8_t* data, size_t len) {
    if (fd_ < 0 || data == nullptr || len == 0) {
        return false;
    }

    size_t total_written = 0;
    while (total_written < len) {
        const ssize_t written = ::write(fd_, data + total_written, len - total_written);
        if (written > 0) {
            total_written += static_cast<size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR) {
            continue;
        }
        RCLCPP_ERROR(logger_, "write failed on %s: %s", port_.c_str(), std::strerror(errno));
        return false;
    }
    return true;
}

bool SerialPort::open_port() {
    if (fd_ >= 0) {
        return true;
    }

    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        RCLCPP_ERROR(logger_, "Failed to open serial port %s: %s", port_.c_str(), std::strerror(errno));
        return false;
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        RCLCPP_ERROR(logger_, "tcgetattr failed for %s: %s", port_.c_str(), std::strerror(errno));
        close_port();
        return false;
    }

    cfmakeraw(&tty);
    const speed_t speed = static_cast<speed_t>(baud_rate_to_speed(baud_rate_));
    cfsetispeed(&tty, speed);
    cfsetospeed(&tty, speed);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        RCLCPP_ERROR(logger_, "tcsetattr failed for %s: %s", port_.c_str(), std::strerror(errno));
        close_port();
        return false;
    }

    tcflush(fd_, TCIFLUSH);
    RCLCPP_INFO(logger_, "Opened referee serial port %s at %d", port_.c_str(), baud_rate_);
    return true;
}

void SerialPort::close_port() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

void SerialPort::receive_loop() {
    std::array<uint8_t, kReadChunkSize> buffer{};

    while (running_.load()) {
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;

        const int poll_result = ::poll(&pfd, 1, 200);
        if (poll_result < 0) {
            if (errno == EINTR) {
                continue;
            }
            RCLCPP_ERROR(logger_, "poll failed on %s: %s", port_.c_str(), std::strerror(errno));
            break;
        }

        if (poll_result == 0 || !(pfd.revents & POLLIN)) {
            continue;
        }

        const ssize_t bytes_read = ::read(fd_, buffer.data(), buffer.size());
        if (bytes_read > 0) {
            if (callback_) {
                callback_(buffer.data(), static_cast<size_t>(bytes_read));
            }
            continue;
        }

        if (bytes_read < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            RCLCPP_ERROR(logger_, "read failed on %s: %s", port_.c_str(), std::strerror(errno));
            break;
        }
    }

    running_.store(false);
}

int SerialPort::baud_rate_to_speed(int baud_rate) {
    switch (baud_rate) {
        case 9600:   return B9600;
        case 19200:  return B19200;
        case 38400:  return B38400;
        case 57600:  return B57600;
        case 115200: return B115200;
        case 230400: return B230400;
        case 460800: return B460800;
        case 921600: return B921600;
        default:     return B115200;
    }
}
