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

namespace {
constexpr size_t kSerialReadChunkSize = 512;
}

void RefereeCommNode::robot_status_cb(void* data) {
    RCLCPP_INFO(this->get_logger(), "Received robot status data");
    ext_game_robot_status_t* robot_status = (ext_game_robot_status_t*)data;
    robot_status_msg_.header.stamp = this->get_clock()->now();
    robot_status_msg_.header.frame_id = "referee";

    robot_status_msg_.robot_id = robot_status->robot_id;
    robot_status_msg_.robot_level = robot_status->robot_level;
    robot_status_msg_.current_hp = robot_status->remain_HP;
    robot_status_msg_.maximum_hp = robot_status->max_HP;
    robot_status_msg_.shooter_barrel_cooling_value = robot_status->shooter_cooling_rate;
    robot_status_msg_.shooter_barrel_heat_limit = robot_status->shooter_cooling_limit;
    robot_status_msg_.chassis_power_limit = robot_status->chassis_power_limit;
    robot_status_msg_.power_management_gimbal_output = robot_status->mains_power.mains_power_gimbal_output;
    robot_status_msg_.power_management_chassis_output = robot_status->mains_power.mains_power_chassis_output;
    robot_status_msg_.power_management_shooter_output = robot_status->mains_power.mains_power_shooter_output;
    robot_status_pub_->publish(robot_status_msg_);
}

void RefereeCommNode::dart_info_cb(void* data) {
    RCLCPP_INFO(this->get_logger(), "Received dart info data");
    ext_dart_info_t* dart_info = (ext_dart_info_t*)data;
    dart_info_msg_.header.stamp = this->get_clock()->now();
    dart_info_msg_.header.frame_id = "referee";

    dart_info_msg_.dart_remaining_time = dart_info->dart_remaining_time;
    dart_info_msg_.recent_hit_target = (dart_info->dart_info >> 0) & 0x07;  // bit 0-2
    dart_info_msg_.accumulated_hit_count = (dart_info->dart_info >> 3) & 0x07;  // bit 3-5
    dart_info_msg_.selected_target = (dart_info->dart_info >> 6) & 0x07;  // bit 6-8

    dart_info_pub_->publish(dart_info_msg_);
}

void RefereeCommNode::radar_mark_data_cb(void* data) {
    RCLCPP_INFO(this->get_logger(), "Received radar mark data");
    ext_radar_mark_data_t* radar_mark_data = (ext_radar_mark_data_t*)data;
    radar_mark_data_msg_.header.stamp = this->get_clock()->now();
    radar_mark_data_msg_.header.frame_id = "referee";

    for (int i = 0; i < 12; ++i) {
        radar_mark_data_msg_.mark_progress[i] = (radar_mark_data->mark_progress >> i) & 0x01;  // bit i
    }

    radar_mark_data_pub_->publish(radar_mark_data_msg_);
}

void RefereeCommNode::game_status_cb(void* data) {
    RCLCPP_INFO(this->get_logger(), "Received game status data");
    ext_game_state_t* game_status = (ext_game_state_t*)data;
    game_status_msg_.header.stamp = this->get_clock()->now();
    game_status_msg_.header.frame_id = "referee";

    game_status_msg_.game_type = game_status->game_data.game_type;
    game_status_msg_.game_progress = game_status->game_data.game_progress;
    game_status_msg_.stage_remain_time = game_status->stage_remain_time;
    game_status_msg_.sync_time_stamp = game_status->SyncTimeStamp;

    game_status_pub_->publish(game_status_msg_);
}

void RefereeCommNode::game_robot_hp_cb(void* data) {
    RCLCPP_INFO(this->get_logger(), "Received game robot HP data");
    ext_game_robot_survivors_t* game_robot_hp = (ext_game_robot_survivors_t*)data;
    game_robot_hp_msg_.header.stamp = this->get_clock()->now();
    game_robot_hp_msg_.header.frame_id = "referee";

    game_robot_hp_msg_.ally_1_robot_hp = game_robot_hp->ally_1_robot_HP;
    game_robot_hp_msg_.ally_2_robot_hp = game_robot_hp->ally_2_robot_HP;
    game_robot_hp_msg_.ally_3_robot_hp = game_robot_hp->ally_3_robot_HP;
    game_robot_hp_msg_.ally_4_robot_hp = game_robot_hp->ally_4_robot_HP;
    game_robot_hp_msg_.reserved = game_robot_hp->reserved;
    game_robot_hp_msg_.ally_7_robot_hp = game_robot_hp->ally_7_robot_HP;
    game_robot_hp_msg_.ally_outpost_hp = game_robot_hp->ally_outpost_HP;
    game_robot_hp_msg_.ally_base_hp = game_robot_hp->ally_base_HP;

    game_robot_hp_pub_->publish(game_robot_hp_msg_);
}

void RefereeCommNode::radar_info_cb(void* data) {
    RCLCPP_INFO(this->get_logger(), "Received radar info data");
    ext_radar_info_t* radar_info = (ext_radar_info_t*)data;
    radar_info_msg_.header.stamp = this->get_clock()->now();
    radar_info_msg_.header.frame_id = "referee";

    radar_info_msg_.double_vulnerability_count_remaining = (radar_info->radar_info >> 0) & 0x01;  // bit 0
    radar_info_msg_.is_double_vulnerability_active = (radar_info->radar_info >> 1) & 0x01;  // bit 1
    radar_info_msg_.interference_difficulty_level = (radar_info->radar_info >> 2) & 0x03;  // bit 2-3
    radar_info_msg_.can_modify_password = (radar_info->radar_info >> 4) & 0x01;  // bit 4

    radar_info_pub_->publish(radar_info_msg_);
}

RefereeCommNode::RefereeCommNode() : Node("referee_comm_node") {
    this->declare_parameter<std::string>("serial_port", "/dev/ttyREFEREE");
    this->declare_parameter<int>("baud_rate", 115200);
    serial_port_ = this->get_parameter("serial_port").as_string();
    serial_baud_rate_ = this->get_parameter("baud_rate").as_int();

    // Publishers with SensorDataQoS
    auto qos = rclcpp::SensorDataQoS();
    dart_info_pub_ =
        this->create_publisher<radar_interfaces::msg::DartInfo>("referee/dart_info", qos);
    game_robot_hp_pub_ =
        this->create_publisher<radar_interfaces::msg::GameRobotHP>("referee/game_robot_hp", qos);
    game_status_pub_ =
        this->create_publisher<radar_interfaces::msg::GameStatus>("referee/game_status", qos);
    radar_info_pub_ =
        this->create_publisher<radar_interfaces::msg::RadarInfo>("referee/radar_info", qos);
    radar_mark_data_pub_ = this->create_publisher<radar_interfaces::msg::RadarMarkData>(
        "referee/radar_mark_data", qos);
    robot_status_pub_ =
        this->create_publisher<radar_interfaces::msg::RobotStatus>("referee/robot_status", qos);
    sentry_info_pub_ =
        this->create_publisher<radar_interfaces::msg::SentryInfo>("referee/sentry_info", qos);

    // zmq_receiver_ = std::make_unique<ZmqReceiver>("tcp://127.0.0.1:5555", ZMQ_PULL);
    // zmq_receiver_->set_callback([this](const uint8_t* data, size_t len) {
    //     std::cout << "[ZMQ] Received data of length: " << len << std::endl;
    //     parse_referee_data(data, len);
    // });
    // zmq_receiver_->start();

    static RefereeCommNode* instance = this;  // For static callback access
    Attach_Ref_rec_callback(Index_game_robot_status, [](void* data) {
        if (instance) {
            instance->robot_status_cb(data);
        }
    });
    Attach_Ref_rec_callback(Index_dart_info, [](void* data) {
        if (instance) {
            instance->dart_info_cb(data);
        }
    });
    Attach_Ref_rec_callback(Index_radar_mark_data_t, [](void* data) {
        if (instance) {
            instance->radar_mark_data_cb(data);
        }
    });
    Attach_Ref_rec_callback(Index_game_state, [](void* data) {
        if (instance) {
            instance->game_status_cb(data);
        }
    });
    Attach_Ref_rec_callback(Index_game_robot_survivors, [](void* data) {
        if (instance) {
            instance->game_robot_hp_cb(data);
        }
    });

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

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RefereeCommNode>());
    rclcpp::shutdown();
    return 0;
}
