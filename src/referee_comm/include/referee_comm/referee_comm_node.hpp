#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "radar_interfaces/msg/dart_info.hpp"
#include "radar_interfaces/msg/game_robot_hp.hpp"
#include "radar_interfaces/msg/game_status.hpp"
#include "radar_interfaces/msg/radar_info.hpp"
#include "radar_interfaces/msg/radar_mark_data.hpp"
#include "radar_interfaces/msg/robot_status.hpp"
#include "radar_interfaces/msg/sentry_info.hpp"
#include "radar_interfaces/msg/target_pos.hpp"
#include "rclcpp/rclcpp.hpp"

#include "referee_comm/serial_port.hpp"
#include "referee_comm/zmq.hpp"

extern "C" {
#include "mod_RefSystem.h"
}

class RefereeCommNode : public rclcpp::Node {
public:
    RefereeCommNode();
    ~RefereeCommNode() override;

    // Getters for publishers
    const rclcpp::Publisher<radar_interfaces::msg::DartInfo>::SharedPtr& dart_info_pub() const { return dart_info_pub_; }
    const rclcpp::Publisher<radar_interfaces::msg::GameRobotHP>::SharedPtr& game_robot_hp_pub() const { return game_robot_hp_pub_; }
    const rclcpp::Publisher<radar_interfaces::msg::GameStatus>::SharedPtr& game_status_pub() const { return game_status_pub_; }
    const rclcpp::Publisher<radar_interfaces::msg::RadarInfo>::SharedPtr& radar_info_pub() const { return radar_info_pub_; }
    const rclcpp::Publisher<radar_interfaces::msg::RadarMarkData>::SharedPtr& radar_mark_data_pub() const { return radar_mark_data_pub_; }
    const rclcpp::Publisher<radar_interfaces::msg::RobotStatus>::SharedPtr& robot_status_pub() const { return robot_status_pub_; }
    const rclcpp::Publisher<radar_interfaces::msg::SentryInfo>::SharedPtr& sentry_info_pub() const { return sentry_info_pub_; }

    // Getters for message buffers
    radar_interfaces::msg::DartInfo& dart_info_msg() { return dart_info_msg_; }
    radar_interfaces::msg::GameRobotHP& game_robot_hp_msg() { return game_robot_hp_msg_; }
    radar_interfaces::msg::GameStatus& game_status_msg() { return game_status_msg_; }
    radar_interfaces::msg::RadarInfo& radar_info_msg() { return radar_info_msg_; }
    radar_interfaces::msg::RadarMarkData& radar_mark_data_msg() { return radar_mark_data_msg_; }
    radar_interfaces::msg::RobotStatus& robot_status_msg() { return robot_status_msg_; }
    radar_interfaces::msg::SentryInfo& sentry_info_msg() { return sentry_info_msg_; }

private:
    void parse_referee_data(const uint8_t* data, size_t len);

    SerialPort serial_port_;
    std::mutex parse_mutex_;

    rclcpp::Publisher<radar_interfaces::msg::DartInfo>::SharedPtr dart_info_pub_;
    rclcpp::Publisher<radar_interfaces::msg::GameRobotHP>::SharedPtr game_robot_hp_pub_;
    rclcpp::Publisher<radar_interfaces::msg::GameStatus>::SharedPtr game_status_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RadarInfo>::SharedPtr radar_info_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RadarMarkData>::SharedPtr radar_mark_data_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RobotStatus>::SharedPtr robot_status_pub_;
    rclcpp::Publisher<radar_interfaces::msg::SentryInfo>::SharedPtr sentry_info_pub_;

    radar_interfaces::msg::DartInfo dart_info_msg_;
    radar_interfaces::msg::GameRobotHP game_robot_hp_msg_;
    radar_interfaces::msg::GameStatus game_status_msg_;
    radar_interfaces::msg::RadarInfo radar_info_msg_;
    radar_interfaces::msg::RadarMarkData radar_mark_data_msg_;
    radar_interfaces::msg::RobotStatus robot_status_msg_;
    radar_interfaces::msg::SentryInfo sentry_info_msg_;

    std::unique_ptr<ZmqReceiver> zmq_receiver_;
};
