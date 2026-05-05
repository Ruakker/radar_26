#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

#include <rclcpp/logger.hpp>

class SerialPort {
public:
    using DataCallback = std::function<void(const uint8_t*, size_t)>;

    SerialPort(std::string port, int baud_rate, rclcpp::Logger logger);
    ~SerialPort();

    bool start(DataCallback cb);
    void stop();
    bool write(const uint8_t* data, size_t len);

private:
    bool open_port();
    void close_port();
    void receive_loop();
    static int baud_rate_to_speed(int baud_rate);

    std::string port_;
    int baud_rate_;
    rclcpp::Logger logger_;

    int fd_{-1};
    std::atomic_bool running_{false};
    std::thread thread_;
    DataCallback callback_;
};
