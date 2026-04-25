#include "referee_comm/referee_comm_node.hpp"

#include <array>
#include <oneapi/tbb/task_arena.h>

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <rclcpp/timer.hpp>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "mod_RefSystem.h"

using namespace std::chrono_literals;

void robot_pos_cb(void* data) {
    ext_ground_robot_position_t* robot_pos = (ext_ground_robot_position_t*)data;
    RCLCPP_INFO(rclcpp::get_logger("RefereeCommNode"), "HERO: [%f, %f]", robot_pos->hero_x,
                robot_pos->hero_y);
    RCLCPP_INFO(rclcpp::get_logger("RefereeCommNode"), "HERO: [%f, %f]", robot_pos->hero_x,
                robot_pos->hero_y);
    RCLCPP_INFO(rclcpp::get_logger("RefereeCommNode"), "ENG: [%f, %f]", robot_pos->engineer_x, robot_pos->engineer_y);
    RCLCPP_INFO(rclcpp::get_logger("RefereeCommNode"), "INFANTRY_3: [%f, %f]", robot_pos->standard_3_x,
                robot_pos->standard_3_y);
    RCLCPP_INFO(rclcpp::get_logger("RefereeCommNode"), "INFANTRY_4: [%f, %f]", robot_pos->standard_4_x,
                robot_pos->standard_4_y);
}

void robot_status_cb(void* data) {
    ext_game_robot_status_t* robot_status = (ext_game_robot_status_t*)data;
    RCLCPP_INFO(rclcpp::get_logger("RefereeCommNode"), "Robot ID: %d, HP: %d/%d", robot_status->robot_id,
                robot_status->remain_HP, robot_status->max_HP);
}

namespace {
constexpr size_t kSerialReadChunkSize = 512;
}

RefereeCommNode::RefereeCommNode() : Node("referee_comm_node") {
    this->declare_parameter<std::string>("serial_port", "/dev/ttyREFEREE");
    this->declare_parameter<int>("baud_rate", 115200);
    serial_port_ = this->get_parameter("serial_port").as_string();
    serial_baud_rate_ = this->get_parameter("baud_rate").as_int();

    // Publishers with SensorDataQoS
    auto qos = rclcpp::SensorDataQoS();
    dart_status_pub_ =
        this->create_publisher<radar_interfaces::msg::DartStatus>("referee/dart_status", qos);
    game_robot_hp_pub_ =
        this->create_publisher<radar_interfaces::msg::GameRobotHP>("referee/game_robot_hp", qos);
    game_status_pub_ =
        this->create_publisher<radar_interfaces::msg::GameStatus>("referee/game_status", qos);
    radar_decision_pub_ =
        this->create_publisher<radar_interfaces::msg::RadarDecision>("referee/radar_decision", qos);
    radar_mark_progress_pub_ = this->create_publisher<radar_interfaces::msg::RadarMarkProgress>(
        "referee/radar_mark_progress", qos);
    robot_status_pub_ =
        this->create_publisher<radar_interfaces::msg::RobotStatus>("referee/robot_status", qos);
    sentry_info_pub_ =
        this->create_publisher<radar_interfaces::msg::SentryInfo>("referee/sentry_info", qos);

    // Timers
    // create_timers();

    zmq_receiver_ = std::make_unique<ZmqReceiver>("tcp://127.0.0.1:5555", ZMQ_PULL);
    zmq_receiver_->set_callback([this](const uint8_t* data, size_t len) {
        std::cout << "[ZMQ] Received data of length: " << len << std::endl;
        parse_referee_data(data, len);
    });
    zmq_receiver_->start();

    RCLCPP_INFO(this->get_logger(), "%zu", sizeof(ext_game_robot_status_t));
    Attach_Ref_rec_callback(Index_land_robot_location_info, robot_pos_cb);
    Attach_Ref_rec_callback(Index_game_robot_status, robot_status_cb);

    start_serial_receiver();

    RCLCPP_INFO(this->get_logger(), "Referee Comm Node started");
}

RefereeCommNode::~RefereeCommNode() {
    close_serial_port();
}

void RefereeCommNode::parse_referee_data(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(parse_mutex_);
    DJI_ProtocolParse(const_cast<uint8_t*>(data), static_cast<uint16_t>(len));
}

int RefereeCommNode::baud_rate_to_speed(int baud_rate) {
    switch (baud_rate) {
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
            return B115200;
    }
}

bool RefereeCommNode::open_serial_port(const std::string& port, int baud_rate) {
    if (serial_fd_ >= 0) {
        return true;
    }

    serial_fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open serial port %s: %s", port.c_str(),
                     std::strerror(errno));
        return false;
    }

    termios tty {};
    if (tcgetattr(serial_fd_, &tty) != 0) {
        RCLCPP_ERROR(this->get_logger(), "tcgetattr failed for %s: %s", port.c_str(), std::strerror(errno));
        close_serial_port();
        return false;
    }

    cfmakeraw(&tty);
    const speed_t speed = static_cast<speed_t>(baud_rate_to_speed(baud_rate));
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

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
        RCLCPP_ERROR(this->get_logger(), "tcsetattr failed for %s: %s", port.c_str(), std::strerror(errno));
        close_serial_port();
        return false;
    }

    tcflush(serial_fd_, TCIFLUSH);
    RCLCPP_INFO(this->get_logger(), "Opened referee serial port %s at %d", port.c_str(), baud_rate);
    return true;
}

bool RefereeCommNode::write_serial_bytes(const uint8_t* data, size_t len) {
    if (serial_fd_ < 0 || data == nullptr || len == 0) {
        return false;
    }

    size_t total_written = 0;
    while (total_written < len) {
        const ssize_t written = ::write(serial_fd_, data + total_written, len - total_written);
        if (written > 0) {
            total_written += static_cast<size_t>(written);
            continue;
        }

        if (written < 0 && errno == EINTR) {
            continue;
        }

        RCLCPP_ERROR(this->get_logger(), "write failed on %s: %s", serial_port_.c_str(), std::strerror(errno));
        return false;
    }

    return true;
}

void RefereeCommNode::close_serial_port() {
    serial_running_.store(false);
    if (serial_thread_.joinable()) {
        serial_thread_.join();
    }
    if (serial_fd_ >= 0) {
        ::close(serial_fd_);
        serial_fd_ = -1;
    }
}

void RefereeCommNode::start_serial_receiver() {
    if (!open_serial_port(serial_port_, serial_baud_rate_)) {
        return;
    }

    serial_running_.store(true);
    serial_thread_ = std::thread(&RefereeCommNode::serial_receive_loop, this);
}

void RefereeCommNode::serial_receive_loop() {
    std::array<uint8_t, kSerialReadChunkSize> buffer{};

    while (serial_running_.load()) {
        pollfd pfd {};
        pfd.fd = serial_fd_;
        pfd.events = POLLIN;

        const int poll_result = ::poll(&pfd, 1, 200);
        if (poll_result < 0) {
            if (errno == EINTR) {
                continue;
            }
            RCLCPP_ERROR(this->get_logger(), "poll failed on %s: %s", serial_port_.c_str(), std::strerror(errno));
            break;
        }

        if (poll_result == 0 || !(pfd.revents & POLLIN)) {
            continue;
        }

        const ssize_t bytes_read = ::read(serial_fd_, buffer.data(), buffer.size());
        if (bytes_read > 0) {
            parse_referee_data(buffer.data(), static_cast<size_t>(bytes_read));
            continue;
        }

        if (bytes_read < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            RCLCPP_ERROR(this->get_logger(), "read failed on %s: %s", serial_port_.c_str(), std::strerror(errno));
            break;
        }
    }

    serial_running_.store(false);
}

void RefereeCommNode::create_timers() {
    // Helper lambda to get frequency
    auto get_freq = [this](const std::string& param_name) -> double {
        this->declare_parameter(param_name, 1.0);
        return this->get_parameter(param_name).as_double();
    };

    // DartStatus
    dart_status_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("dart_status.frequency")), [this]() {
            dart_status_msg_.header.stamp = this->now();
            dart_status_msg_.header.frame_id = "referee";
            dart_status_pub_->publish(dart_status_msg_);
        });

    // GameRobotHP
    game_robot_hp_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("game_robot_hp.frequency")), [this]() {
            game_robot_hp_msg_.header.stamp = this->now();
            game_robot_hp_msg_.header.frame_id = "referee";
            game_robot_hp_pub_->publish(game_robot_hp_msg_);
        });

    // GameStatus
    game_status_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("game_status.frequency")), [this]() {
            auto now = this->now();
            game_status_msg_.header.stamp = now;
            game_status_msg_.header.frame_id = "referee";
            game_status_msg_.sync_time_stamp = now.nanoseconds();
            game_status_pub_->publish(game_status_msg_);
        });

    // RadarDecision
    radar_decision_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("radar_decision.frequency")), [this]() {
            radar_decision_msg_.header.stamp = this->now();
            radar_decision_msg_.header.frame_id = "referee";
            radar_decision_pub_->publish(radar_decision_msg_);
        });

    // RadarMarkProgress
    radar_mark_progress_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("radar_mark_progress.frequency")), [this]() {
            radar_mark_progress_msg_.header.stamp = this->now();
            radar_mark_progress_msg_.header.frame_id = "referee";
            for (int i = 0; i < 10; ++i) radar_mark_progress_msg_.mark_progress[i] = 1;
            radar_mark_progress_pub_->publish(radar_mark_progress_msg_);
        });

    // RobotStatus
    robot_status_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("robot_status.frequency")), [this]() {
            robot_status_msg_.header.stamp = this->now();
            robot_status_msg_.header.frame_id = "referee";
            robot_status_pub_->publish(robot_status_msg_);
        });

    // SentryInfo
    sentry_info_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / get_freq("sentry_info.frequency")), [this]() {
            sentry_info_msg_.header.stamp = this->now();
            sentry_info_msg_.header.frame_id = "referee";
            sentry_info_pub_->publish(sentry_info_msg_);
        });
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RefereeCommNode>());
    rclcpp::shutdown();
    return 0;
}
