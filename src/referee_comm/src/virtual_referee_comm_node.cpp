#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "radar_interfaces/msg/dart_status.hpp"
#include "radar_interfaces/msg/game_robot_hp.hpp"
#include "radar_interfaces/msg/game_status.hpp"
#include "radar_interfaces/msg/radar_decision.hpp"
#include "radar_interfaces/msg/radar_mark_progress.hpp"
#include "radar_interfaces/msg/robot_status.hpp"
#include "radar_interfaces/msg/sentry_info.hpp"
// TargetPos is not a topic, but used in others
#include "radar_interfaces/msg/target_pos.hpp"

using namespace std::chrono_literals;

class VirtualRefereeCommNode : public rclcpp::Node
{
public:
  VirtualRefereeCommNode()
  : Node("virtual_referee_comm_node")
  {
    // Publishers with SensorDataQoS
    auto qos = rclcpp::SensorDataQoS();
    dart_status_pub_ = this->create_publisher<radar_interfaces::msg::DartStatus>("referee/dart_status", qos);
    game_robot_hp_pub_ = this->create_publisher<radar_interfaces::msg::GameRobotHP>("referee/game_robot_hp", qos);
    game_status_pub_ = this->create_publisher<radar_interfaces::msg::GameStatus>("referee/game_status", qos);
    radar_decision_pub_ = this->create_publisher<radar_interfaces::msg::RadarDecision>("referee/radar_decision", qos);
    radar_mark_progress_pub_ = this->create_publisher<radar_interfaces::msg::RadarMarkProgress>("referee/radar_mark_progress", qos);
    robot_status_pub_ = this->create_publisher<radar_interfaces::msg::RobotStatus>("referee/robot_status", qos);
    sentry_info_pub_ = this->create_publisher<radar_interfaces::msg::SentryInfo>("referee/sentry_info", qos);

    // Initialize messages with parameters
    init_messages();

    // Timers
    create_timers();

    RCLCPP_INFO(this->get_logger(), "Virtual Referee Comm Node started");
  }

private:
  void init_messages()
  {
    // DartStatus
    this->declare_parameter("dart_status.dart_remaining_time", 120);
    this->declare_parameter("dart_status.recent_hit_target", 1);
    this->declare_parameter("dart_status.accumulated_hit_count", 2);
    this->declare_parameter("dart_status.selected_target", 1);

    dart_status_msg_.dart_remaining_time = this->get_parameter("dart_status.dart_remaining_time").as_int();
    dart_status_msg_.recent_hit_target = this->get_parameter("dart_status.recent_hit_target").as_int();
    dart_status_msg_.accumulated_hit_count = this->get_parameter("dart_status.accumulated_hit_count").as_int();
    dart_status_msg_.selected_target = this->get_parameter("dart_status.selected_target").as_int();

    // GameRobotHP
    this->declare_parameter("game_robot_hp.ally_outpost_hp", 1500);
    this->declare_parameter("game_robot_hp.ally_base_hp", 5000);

    game_robot_hp_msg_.ally_outpost_hp = this->get_parameter("game_robot_hp.ally_outpost_hp").as_int();
    game_robot_hp_msg_.ally_base_hp = this->get_parameter("game_robot_hp.ally_base_hp").as_int();

    // GameStatus
    this->declare_parameter("game_status.game_type", 1);
    this->declare_parameter("game_status.game_progress", 4);
    this->declare_parameter("game_status.stage_remain_time", 300);

    game_status_msg_.game_type = this->get_parameter("game_status.game_type").as_int();
    game_status_msg_.game_progress = this->get_parameter("game_status.game_progress").as_int();
    game_status_msg_.stage_remain_time = this->get_parameter("game_status.stage_remain_time").as_int();

    // RadarDecision
    this->declare_parameter("radar_decision.double_vulnerability_count_remaining", 1);
    this->declare_parameter("radar_decision.is_double_vulnerability_active", 0);
    this->declare_parameter("radar_decision.interference_difficulty_level", 1);
    this->declare_parameter("radar_decision.can_modify_password", 1);

    radar_decision_msg_.double_vulnerability_count_remaining = this->get_parameter("radar_decision.double_vulnerability_count_remaining").as_int();
    radar_decision_msg_.is_double_vulnerability_active = this->get_parameter("radar_decision.is_double_vulnerability_active").as_int();
    radar_decision_msg_.interference_difficulty_level = this->get_parameter("radar_decision.interference_difficulty_level").as_int();
    radar_decision_msg_.can_modify_password = this->get_parameter("radar_decision.can_modify_password").as_int();

    // RadarMarkProgress
    for(int i=0; i<10; ++i) radar_mark_progress_msg_.mark_progress[i] = 0;

    // RobotStatus
    this->declare_parameter("robot_status.robot_id", 1);
    this->declare_parameter("robot_status.robot_level", 3);
    this->declare_parameter("robot_status.current_hp", 400);
    this->declare_parameter("robot_status.max_hp", 600);
    this->declare_parameter("robot_status.shooter_barrel_cooling_value", 100);
    this->declare_parameter("robot_status.shooter_barrel_heat_limit", 200);
    this->declare_parameter("robot_status.chassis_power_limit", 120);
    this->declare_parameter("robot_status.power_management_gimbal_output", 1);
    this->declare_parameter("robot_status.power_management_chassis_output", 1);
    this->declare_parameter("robot_status.power_management_shooter_output", 1);

    robot_status_msg_.robot_id = this->get_parameter("robot_status.robot_id").as_int();
    robot_status_msg_.robot_level = this->get_parameter("robot_status.robot_level").as_int();
    robot_status_msg_.current_hp = this->get_parameter("robot_status.current_hp").as_int();
    robot_status_msg_.max_hp = this->get_parameter("robot_status.max_hp").as_int();
    robot_status_msg_.shooter_barrel_cooling_value = this->get_parameter("robot_status.shooter_barrel_cooling_value").as_int();
    robot_status_msg_.shooter_barrel_heat_limit = this->get_parameter("robot_status.shooter_barrel_heat_limit").as_int();
    robot_status_msg_.chassis_power_limit = this->get_parameter("robot_status.chassis_power_limit").as_int();
    robot_status_msg_.power_management_gimbal_output = this->get_parameter("robot_status.power_management_gimbal_output").as_int();
    robot_status_msg_.power_management_chassis_output = this->get_parameter("robot_status.power_management_chassis_output").as_int();
    robot_status_msg_.power_management_shooter_output = this->get_parameter("robot_status.power_management_shooter_output").as_int();

    // SentryInfo
    for (int i = 0; i < 5; ++i) {
        sentry_info_msg_.f_target_pos[i].x = 0;
        sentry_info_msg_.f_target_pos[i].y = 0;
    }
  }

  void create_timers()
  {
    // Helper lambda to get frequency
    auto get_freq = [this](const std::string & param_name) -> double {
      this->declare_parameter(param_name, 1.0);
      return this->get_parameter(param_name).as_double();
    };

    // DartStatus
    dart_status_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("dart_status.frequency")),
      [this]() {
        dart_status_msg_.header.stamp = this->now();
        dart_status_msg_.header.frame_id = "referee";
        dart_status_pub_->publish(dart_status_msg_);
      });

    // GameRobotHP
    game_robot_hp_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("game_robot_hp.frequency")),
      [this]() {
        game_robot_hp_msg_.header.stamp = this->now();
        game_robot_hp_msg_.header.frame_id = "referee";
        game_robot_hp_pub_->publish(game_robot_hp_msg_);
      });

    // GameStatus
    game_status_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("game_status.frequency")),
      [this]() {
        auto now = this->now();
        game_status_msg_.header.stamp = now;
        game_status_msg_.header.frame_id = "referee";
        game_status_msg_.sync_time_stamp = now.nanoseconds();
        game_status_pub_->publish(game_status_msg_);
      });

    // RadarDecision
    radar_decision_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("radar_decision.frequency")),
      [this]() {
        radar_decision_msg_.header.stamp = this->now();
        radar_decision_msg_.header.frame_id = "referee";
        radar_decision_pub_->publish(radar_decision_msg_);
      });

    // RadarMarkProgress
    radar_mark_progress_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("radar_mark_progress.frequency")),
      [this]() {
        radar_mark_progress_msg_.header.stamp = this->now();
        radar_mark_progress_msg_.header.frame_id = "referee";
        for (int i = 0; i < 10; ++i)
          radar_mark_progress_msg_.mark_progress[i] = 1;
        radar_mark_progress_pub_->publish(radar_mark_progress_msg_);
      });

    // RobotStatus
    robot_status_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("robot_status.frequency")),
      [this]() {
        robot_status_msg_.header.stamp = this->now();
        robot_status_msg_.header.frame_id = "referee";
        robot_status_pub_->publish(robot_status_msg_);
      });

    // SentryInfo
    sentry_info_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / get_freq("sentry_info.frequency")),
      [this]() {
        sentry_info_msg_.header.stamp = this->now();
        sentry_info_msg_.header.frame_id = "referee";
        sentry_info_pub_->publish(sentry_info_msg_);
      });
  }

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
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VirtualRefereeCommNode>());
  rclcpp::shutdown();
  return 0;
}
