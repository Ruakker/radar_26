#include "referee_comm/referee_comm_node.hpp"

#include "referee_comm/referee_callbacks.hpp"

using namespace std::chrono_literals;

RefereeCommNode::RefereeCommNode()
    : Node("referee_comm_node") {
    auto serial_port = this->declare_parameter<std::string>("serial_port", "/dev/ttyREFEREE");
    auto baud_rate = this->declare_parameter<int>("baud_rate", 115200);

    // 配置串口（必须在 RefSystem_Init 之前调用）
    Ref_System_SetSerial(serial_port.c_str(), baud_rate);

    auto qos = rclcpp::SensorDataQoS();
    dart_info_pub_ = this->create_publisher<radar_interfaces::msg::DartInfo>("referee/dart_info", qos);
    game_robot_hp_pub_ = this->create_publisher<radar_interfaces::msg::GameRobotHP>("referee/game_robot_hp", qos);
    game_status_pub_ = this->create_publisher<radar_interfaces::msg::GameStatus>("referee/game_status", qos);
    radar_info_pub_ = this->create_publisher<radar_interfaces::msg::RadarInfo>("referee/radar_info", qos);
    radar_mark_data_pub_ = this->create_publisher<radar_interfaces::msg::RadarMarkData>("referee/radar_mark_data", qos);
    robot_status_pub_ = this->create_publisher<radar_interfaces::msg::RobotStatus>("referee/robot_status", qos);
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
    Attach_Ref_rec_callback(Index_radar_info_t, [](void* data) {
        if (instance) radar_info_cb(instance, data);
    });

    // 在独立线程中初始化裁判系统（会阻塞等待 self_id）
    init_thread_ = std::thread([this]() {
        RCLCPP_INFO(this->get_logger(), "RefSystem_Init: waiting for self_id...");
        rt_err_t err = RefSystem_Init();
        if (err != RT_EOK) {
            RCLCPP_ERROR(this->get_logger(), "RefSystem_Init failed: %ld", err);
        } else {
            RCLCPP_INFO(this->get_logger(), "RefSystem_Init: self_id received, referee system ready");
        }
    });

    // GNURadio ZMQ 通信
    auto send_endpoint = this->declare_parameter<std::string>("gnuradio_send_endpoint", "tcp://127.0.0.1:5556");
    auto info_recv_endpoint = this->declare_parameter<std::string>("gnuradio_info_recv_endpoint", "tcp://127.0.0.1:5557");
    auto interference_recv_endpoint = this->declare_parameter<std::string>("gnuradio_interference_recv_endpoint", "tcp://127.0.0.1:5558");
    auto heartbeat_ms = this->declare_parameter<int>("gnuradio_heartbeat_ms", 1000);

    zmq_sender_ = std::make_unique<ZmqSender>(send_endpoint, ZMQ_PUSH);
    zmq_sender_->start();

    // 信息波接收 — 解析 DJI 协议帧，触发回调
    gnuradio_info_receiver_ = std::make_unique<ZmqReceiver>(info_recv_endpoint, ZMQ_PULL);
    gnuradio_info_receiver_->set_callback([this](const uint8_t* data, size_t len) {
        std::string hex;
        hex.reserve(len * 3);
        for (size_t i = 0; i < len; ++i) {
            char buf[4];
            snprintf(buf, sizeof(buf), "%02X ", data[i]);
            hex += buf;
        }
        RCLCPP_INFO(this->get_logger(), "GNURadio info recv [%zu bytes]: %s", len, hex.c_str());
        parse_referee_data(data, len);
    });
    gnuradio_info_receiver_->start();

    // 干扰波接收 — 同样走 DJI 协议解析
    gnuradio_interference_receiver_ = std::make_unique<ZmqReceiver>(interference_recv_endpoint, ZMQ_PULL);
    gnuradio_interference_receiver_->set_callback([this](const uint8_t* data, size_t len) {
        std::string hex;
        hex.reserve(len * 3);
        for (size_t i = 0; i < len; ++i) {
            char buf[4];
            snprintf(buf, sizeof(buf), "%02X ", data[i]);
            hex += buf;
        }
        RCLCPP_INFO(this->get_logger(), "GNURadio interference recv [%zu bytes]: %s", len, hex.c_str());
        parse_referee_data(data, len);
    });
    gnuradio_interference_receiver_->start();

    // 心跳定时器
    heartbeat_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(heartbeat_ms),
        [this]() { send_difficulty(last_difficulty_level_); });

    RCLCPP_INFO(this->get_logger(), "Referee Comm Node started");
}

RefereeCommNode::~RefereeCommNode() {
    heartbeat_timer_.reset();
    if (gnuradio_info_receiver_) gnuradio_info_receiver_->stop();
    if (gnuradio_interference_receiver_) gnuradio_interference_receiver_->stop();
    if (zmq_sender_) zmq_sender_->stop();
    if (init_thread_.joinable()) init_thread_.join();
}

void RefereeCommNode::parse_referee_data(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(parse_mutex_);
    DJI_ProtocolParse(const_cast<uint8_t*>(data), static_cast<uint16_t>(len));
}

void RefereeCommNode::send_difficulty(uint8_t difficulty) {
    if (difficulty < 1 || difficulty > 3) return;
    GnuradioDifficultyCmd cmd{difficulty};
    std::lock_guard<std::mutex> lock(sender_mutex_);
    if (zmq_sender_) {
        zmq_sender_->send(reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd));
        RCLCPP_INFO(this->get_logger(), "Sent difficulty command to GNURadio: %u", difficulty);
    }
}

void RefereeCommNode::notify_difficulty_change(uint8_t difficulty) {
    if (difficulty < 1 || difficulty > 3) return;
    if (difficulty == last_difficulty_level_) return;
    last_difficulty_level_ = difficulty;
    send_difficulty(difficulty);
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RefereeCommNode>());
    rclcpp::shutdown();
    return 0;
}
