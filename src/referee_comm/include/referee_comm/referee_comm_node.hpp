#include <chrono>
#include <atomic>
#include <mutex>
#include <memory>
#include <rclcpp/timer.hpp>
#include <string>
#include <thread>
#include <vector>

#include "radar_interfaces/msg/dart_info.hpp"
#include "radar_interfaces/msg/game_robot_hp.hpp"
#include "radar_interfaces/msg/game_status.hpp"
#include "radar_interfaces/msg/radar_info.hpp"
#include "radar_interfaces/msg/radar_mark_data.hpp"
#include "radar_interfaces/msg/robot_status.hpp"
#include "radar_interfaces/msg/sentry_info.hpp"
#include "radar_interfaces/msg/target_pos.hpp"
#include "rclcpp/rclcpp.hpp"

#include "referee_comm/zmq.hpp"

extern "C" {
    #include "mod_RefSystem.h"
}

class RefereeCommNode : public rclcpp::Node {
   public:
    RefereeCommNode();
    ~RefereeCommNode() override;

    void robot_status_cb(void* data);
    void dart_info_cb(void* data);
    void radar_mark_data_cb(void* data);
    void game_status_cb(void* data);
    void game_robot_hp_cb(void* data);
    void radar_info_cb(void* data);

   private:
    void create_timers();
    void start_serial_receiver();
    void serial_receive_loop();
    bool open_serial_port(const std::string& port, int baud_rate);
    bool write_serial_bytes(const uint8_t* data, size_t len);
    void close_serial_port();
    void parse_referee_data(const uint8_t* data, size_t len);
    static int baud_rate_to_speed(int baud_rate);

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
    std::mutex parse_mutex_;
    std::thread serial_thread_;
    std::atomic_bool serial_running_{false};
    int serial_fd_{-1};
    std::string serial_port_;
    int serial_baud_rate_{115200};
    rclcpp::TimerBase::SharedPtr test_timer_;
};