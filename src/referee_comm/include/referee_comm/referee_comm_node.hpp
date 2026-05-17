#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "radar_interfaces/msg/dart_info.hpp"
#include "radar_interfaces/msg/game_robot_hp.hpp"
#include "radar_interfaces/msg/game_status.hpp"
#include "radar_interfaces/msg/radar_client_cmd.hpp"
#include "radar_interfaces/msg/radar_info.hpp"
#include "radar_interfaces/msg/radar_mark_data.hpp"
#include "radar_interfaces/msg/robot_status.hpp"
#include "radar_interfaces/msg/target_pos.hpp"
#include "rclcpp/rclcpp.hpp"

#include "referee_comm/zmq.hpp"
#include "referee_comm/zmq_dji_parser.hpp"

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
    void notify_difficulty_change(uint8_t difficulty);

    // Getters for message buffers
    radar_interfaces::msg::DartInfo& dart_info_msg() { return dart_info_msg_; }
    radar_interfaces::msg::GameRobotHP& game_robot_hp_msg() { return game_robot_hp_msg_; }
    radar_interfaces::msg::GameStatus& game_status_msg() { return game_status_msg_; }
    radar_interfaces::msg::RadarInfo& radar_info_msg() { return radar_info_msg_; }
    radar_interfaces::msg::RadarMarkData& radar_mark_data_msg() { return radar_mark_data_msg_; }
    radar_interfaces::msg::RobotStatus& robot_status_msg() { return robot_status_msg_; }

    // 雷达决策数据访问（供 Decision_Set_Operation 回调使用）
    radar_map_robot_data_t radar_map_data_{};
    std::mutex radar_map_mutex_;
    radar_cmd_info_t radar_cmd_data_{};
    std::mutex radar_cmd_mutex_;

private:
    void send_difficulty(uint8_t difficulty);
    void radar_client_cmd_cb(const radar_interfaces::msg::RadarClientCmd::SharedPtr msg);

    std::thread init_thread_;
    std::mutex sender_mutex_;

    rclcpp::Publisher<radar_interfaces::msg::DartInfo>::SharedPtr dart_info_pub_;
    rclcpp::Publisher<radar_interfaces::msg::GameRobotHP>::SharedPtr game_robot_hp_pub_;
    rclcpp::Publisher<radar_interfaces::msg::GameStatus>::SharedPtr game_status_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RadarInfo>::SharedPtr radar_info_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RadarMarkData>::SharedPtr radar_mark_data_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RobotStatus>::SharedPtr robot_status_pub_;
    radar_interfaces::msg::DartInfo dart_info_msg_;
    radar_interfaces::msg::GameRobotHP game_robot_hp_msg_;
    radar_interfaces::msg::GameStatus game_status_msg_;
    radar_interfaces::msg::RadarInfo radar_info_msg_;
    radar_interfaces::msg::RadarMarkData radar_mark_data_msg_;
    radar_interfaces::msg::RobotStatus robot_status_msg_;
    std::unique_ptr<ZmqReceiver> zmq_receiver_;

    // GNURadio ZMQ 通信
    std::unique_ptr<ZmqSender> zmq_sender_;
    std::unique_ptr<ZmqReceiver> gnuradio_info_receiver_;
    std::unique_ptr<ZmqReceiver> gnuradio_interference_receiver_;
    uint8_t last_difficulty_level_{1};

    rclcpp::TimerBase::SharedPtr heartbeat_timer_;

    // 雷达决策
    rclcpp::Subscription<radar_interfaces::msg::RadarClientCmd>::SharedPtr radar_client_cmd_sub_;

    // ZMQ DJI 协议解析器（独立于串口路径）
    ZmqDjiParser zmq_parser_;
    int zmq_info_stream_{-1};
    int zmq_interference_stream_{-1};

    // 0x0A01 敌方坐标（ZMQ 优先，超时回退 ROS）
    opponent_position_t zmq_opponent_pos_{};
    std::chrono::steady_clock::time_point zmq_opponent_pos_time_{};
    int sdr_pos_timeout_ms_{1000};
};
