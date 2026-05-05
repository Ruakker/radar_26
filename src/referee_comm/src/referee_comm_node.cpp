#include "referee_comm/referee_comm_node.hpp"

#include "referee_comm/referee_callbacks.hpp"

using namespace std::chrono_literals;

RefereeCommNode::RefereeCommNode()
    : Node("referee_comm_node"),
      serial_port_(this->declare_parameter<std::string>("serial_port", "/dev/ttyREFEREE"),
                   this->declare_parameter<int>("baud_rate", 115200),
                   this->get_logger()) {
    auto qos = rclcpp::SensorDataQoS();
    dart_info_pub_ = this->create_publisher<radar_interfaces::msg::DartInfo>("referee/dart_info", qos);
    game_robot_hp_pub_ = this->create_publisher<radar_interfaces::msg::GameRobotHP>("referee/game_robot_hp", qos);
    game_status_pub_ = this->create_publisher<radar_interfaces::msg::GameStatus>("referee/game_status", qos);
    radar_info_pub_ = this->create_publisher<radar_interfaces::msg::RadarInfo>("referee/radar_info", qos);
    radar_mark_data_pub_ = this->create_publisher<radar_interfaces::msg::RadarMarkData>("referee/radar_mark_data", qos);
    robot_status_pub_ = this->create_publisher<radar_interfaces::msg::RobotStatus>("referee/robot_status", qos);
    sentry_info_pub_ = this->create_publisher<radar_interfaces::msg::SentryInfo>("referee/sentry_info", qos);

    static RefereeCommNode* instance = this;
    Attach_Ref_rec_callback(Index_game_robot_status, [](void* data) {
        if (instance) robot_status_cb(instance, data);
    });
    Attach_Ref_rec_callback(Index_dart_info, [](void* data) {
        if (instance) dart_info_cb(instance, data);
    });
    Attach_Ref_rec_callback(Index_radar_mark_data_t, [](void* data) {
        if (instance) radar_mark_data_cb(instance, data);
    });
    Attach_Ref_rec_callback(Index_game_state, [](void* data) {
        if (instance) game_status_cb(instance, data);
    });
    Attach_Ref_rec_callback(Index_game_robot_survivors, [](void* data) {
        if (instance) game_robot_hp_cb(instance, data);
    });

    serial_port_.start([this](const uint8_t* data, size_t len) {
        parse_referee_data(data, len);
    });

    RCLCPP_INFO(this->get_logger(), "Referee Comm Node started");
}

RefereeCommNode::~RefereeCommNode() {
    serial_port_.stop();
}

void RefereeCommNode::parse_referee_data(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(parse_mutex_);
    DJI_ProtocolParse(const_cast<uint8_t*>(data), static_cast<uint16_t>(len));
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RefereeCommNode>());
    rclcpp::shutdown();
    return 0;
}
