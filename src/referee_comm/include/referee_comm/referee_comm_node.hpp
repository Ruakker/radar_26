#include <chrono>
#include <memory>
#include <rclcpp/timer.hpp>
#include <string>
#include <vector>

#include "radar_interfaces/msg/dart_status.hpp"
#include "radar_interfaces/msg/game_robot_hp.hpp"
#include "radar_interfaces/msg/game_status.hpp"
#include "radar_interfaces/msg/radar_decision.hpp"
#include "radar_interfaces/msg/radar_mark_progress.hpp"
#include "radar_interfaces/msg/robot_status.hpp"
#include "radar_interfaces/msg/sentry_info.hpp"
#include "radar_interfaces/msg/target_pos.hpp"
#include "rclcpp/rclcpp.hpp"

#include "referee_comm/zmq.hpp"

extern "C" {
    #include "referee/mod_RefSystem.h"
}

class RefereeCommNode : public rclcpp::Node {
   public:
    RefereeCommNode();

   private:
    void init_messages();

    void create_timers();

    rclcpp::TimerBase::SharedPtr dart_status_timer_;
    rclcpp::TimerBase::SharedPtr game_robot_hp_timer_;
    rclcpp::TimerBase::SharedPtr game_status_timer_;
    rclcpp::TimerBase::SharedPtr radar_decision_timer_;
    rclcpp::TimerBase::SharedPtr radar_mark_progress_timer_;
    rclcpp::TimerBase::SharedPtr robot_status_timer_;
    rclcpp::TimerBase::SharedPtr sentry_info_timer_;

    rclcpp::Publisher<radar_interfaces::msg::DartStatus>::SharedPtr dart_status_pub_;
    rclcpp::Publisher<radar_interfaces::msg::GameRobotHP>::SharedPtr game_robot_hp_pub_;
    rclcpp::Publisher<radar_interfaces::msg::GameStatus>::SharedPtr game_status_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RadarDecision>::SharedPtr radar_decision_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RadarMarkProgress>::SharedPtr radar_mark_progress_pub_;
    rclcpp::Publisher<radar_interfaces::msg::RobotStatus>::SharedPtr robot_status_pub_;
    rclcpp::Publisher<radar_interfaces::msg::SentryInfo>::SharedPtr sentry_info_pub_;

    radar_interfaces::msg::DartStatus dart_status_msg_;
    radar_interfaces::msg::GameRobotHP game_robot_hp_msg_;
    radar_interfaces::msg::GameStatus game_status_msg_;
    radar_interfaces::msg::RadarDecision radar_decision_msg_;
    radar_interfaces::msg::RadarMarkProgress radar_mark_progress_msg_;
    radar_interfaces::msg::RobotStatus robot_status_msg_;
    radar_interfaces::msg::SentryInfo sentry_info_msg_;

    std::unique_ptr<ZmqReceiver> zmq_receiver_;
    rclcpp::TimerBase::SharedPtr test_timer_;
};