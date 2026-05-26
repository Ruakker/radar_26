#include "referee_comm/referee_comm_node.hpp"

#include "referee_comm/referee_callbacks.hpp"
#include "referee_comm/referee_logger.hpp"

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
    radar_mark_progress_pub_ = this->create_publisher<radar_interfaces::msg::RadarMarkProgress>("referee/radar_mark_progress", qos);
    robot_status_pub_ = this->create_publisher<radar_interfaces::msg::RobotStatus>("referee/robot_status", qos);
    fire_cmd_pub_ = this->create_publisher<std_msgs::msg::Bool>("referee/fire_cmd", qos);
    static RefereeCommNode* instance = this;

    // ===== 串口路径：RefSystem_V2 回调 =====
    Attach_Ref_rec_callback(Index_game_robot_status, [](void* data) {
        if (instance) robot_status_cb(instance, data);
    });
    Attach_Ref_rec_callback(Index_dart_info, [](void* data) {
        if (instance) dart_info_cb(instance, data);
    });
    Attach_Ref_rec_callback(Index_radar_mark_data_t, [](void* data) {
        if (instance) radar_mark_progress_cb(instance, data);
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

    // 雷达决策：注册回调（必须在 RefSystem_Init 之前）
    Decision_Set_Operation(
        []() -> radar_cmd_info_t {
            if (!instance) return radar_cmd_info_t{};
            std::lock_guard<std::mutex> lock(instance->radar_cmd_mutex_);
            RCLCPP_INFO(instance->get_logger(), "Sent radar command, password: %c%c%c%c%c%c, reversed=%u",
                        instance->radar_cmd_data_.password_1, instance->radar_cmd_data_.password_2,
                        instance->radar_cmd_data_.password_3, instance->radar_cmd_data_.password_4,
                        instance->radar_cmd_data_.password_5, instance->radar_cmd_data_.password_6,
                        instance->key_flipped_ ? 1 : 0);
            return instance->radar_cmd_data_;
        },
        []() -> radar_map_robot_data_t {
            if (!instance) return radar_map_robot_data_t{};
            std::lock_guard<std::mutex> lock(instance->radar_map_mutex_);
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - instance->zmq_opponent_pos_time_).count();
            if (elapsed < instance->sdr_pos_timeout_ms_) {
                auto& z = instance->zmq_opponent_pos_;
                instance->radar_map_data_.opponent_hero_position_x = z.opponent_hero_position_x;
                instance->radar_map_data_.opponent_hero_position_y = z.opponent_hero_position_y;
                instance->radar_map_data_.opponent_engineer_position_x = z.opponent_engineer_position_x;
                instance->radar_map_data_.opponent_engineer_position_y = z.opponent_engineer_position_y;
                instance->radar_map_data_.opponent_infantry_3_position_x = z.opponent_infantry_3_position_x;
                instance->radar_map_data_.opponent_infantry_3_position_y = z.opponent_infantry_3_position_y;
                instance->radar_map_data_.opponent_infantry_4_position_x = z.opponent_infantry_4_position_x;
                instance->radar_map_data_.opponent_infantry_4_position_y = z.opponent_infantry_4_position_y;
                instance->radar_map_data_.opponent_aerial_position_x = z.opponent_aerial_position_x;
                instance->radar_map_data_.opponent_aerial_position_y = z.opponent_aerial_position_y;
                instance->radar_map_data_.opponent_sentry_position_x = z.opponent_sentry_position_x;
                instance->radar_map_data_.opponent_sentry_position_y = z.opponent_sentry_position_y;
            }
            RCLCPP_INFO(instance->get_logger(), "Sent radar map data (ZMQ %s, elapsed=%dms)", (elapsed < instance->sdr_pos_timeout_ms_) ? "used" : "timeout", static_cast<int>(elapsed));
            // 同步多机通信：将敌方坐标发送给己方机器人
            instance->send_com_opponent_position_impl(instance->radar_map_data_);
            return instance->radar_map_data_;
        }
    );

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

    // ===== ZMQ 路径：独立 DJI 协议解析 =====
    // 信息波流：0x0A01~0x0A05（数据自动存储，暂无额外回调）
    zmq_info_stream_ = zmq_parser_.add_stream();
    // 干扰波流：0x0A06
    zmq_interference_stream_ = zmq_parser_.add_stream();

    // 0x0A06 干扰波密钥 → 填充 radar_cmd_data_
    zmq_parser_.attach_callback(Index_opponent_key_t, [](void* data) {
        if (!instance) return;
        auto* key = static_cast<opponent_key_t*>(data);
        std::lock_guard<std::mutex> lock(instance->radar_cmd_mutex_);
        instance->radar_cmd_data_.password_cmd = 2;  // 将破解密钥提交给服务器验证
        instance->raw_key_[0] = key->opponent_key_1;
        instance->raw_key_[1] = key->opponent_key_2;
        instance->raw_key_[2] = key->opponent_key_3;
        instance->raw_key_[3] = key->opponent_key_4;
        instance->raw_key_[4] = key->opponent_key_5;
        instance->raw_key_[5] = key->opponent_key_6;
        instance->apply_key_to_cmd();
        RCLCPP_INFO(instance->get_logger(), "Received opponent key: [%c%c%c%c%c%c]",
                    key->opponent_key_1, key->opponent_key_2, key->opponent_key_3,
                    key->opponent_key_4, key->opponent_key_5, key->opponent_key_6);
    });

    // 0x0A01 敌方坐标 → 优先于 ROS 订阅数据
    zmq_parser_.attach_callback(Index_opponent_position_t, [](void* data) {
        if (!instance) return;
        auto* pos = static_cast<opponent_position_t*>(data);
        std::lock_guard<std::mutex> lock(instance->radar_map_mutex_);
        instance->zmq_opponent_pos_ = *pos;
        instance->zmq_opponent_pos_time_ = std::chrono::steady_clock::now();
    });

    // GNURadio ZMQ 通信
    auto send_endpoint = this->declare_parameter<std::string>("gnuradio_send_endpoint", "tcp://127.0.0.1:5556");
    auto info_recv_endpoint = this->declare_parameter<std::string>("gnuradio_info_recv_endpoint", "tcp://127.0.0.1:5557");
    auto interference_recv_endpoint = this->declare_parameter<std::string>("gnuradio_interference_recv_endpoint", "tcp://127.0.0.1:5558");
    auto heartbeat_ms = this->declare_parameter<int>("gnuradio_heartbeat_ms", 1000);
    sdr_pos_timeout_ms_ = this->declare_parameter<int>("sdr_pos_timeout_ms", 1000);

    // 双倍易伤触发阈值
    time_threshold_1_ = this->declare_parameter<int>("dv_time_threshold_1", 210);
    time_threshold_2_ = this->declare_parameter<int>("dv_time_threshold_2", 120);
    hp_threshold_1_ = this->declare_parameter<int>("dv_hp_threshold_1", 3000);
    hp_threshold_2_ = this->declare_parameter<int>("dv_hp_threshold_2", 2000);

    zmq_sender_ = std::make_unique<ZmqSender>(send_endpoint, ZMQ_PUSH);
    zmq_sender_->start();

    // 信息波接收 → ZMQ 独立解析器
    gnuradio_info_receiver_ = std::make_unique<ZmqReceiver>(info_recv_endpoint, ZMQ_PULL);
    gnuradio_info_receiver_->set_callback([this](const uint8_t* data, size_t len) {
        RCLCPP_DEBUG(this->get_logger(), "GNURadio info recv [%zu bytes]", len);
        RefereeLogger::instance().log("ZMQ_RX_INFO", data, len);
        zmq_parser_.parse(zmq_info_stream_, data, len);
    });
    gnuradio_info_receiver_->start();

    // 干扰波接收 → ZMQ 独立解析器
    gnuradio_interference_receiver_ = std::make_unique<ZmqReceiver>(interference_recv_endpoint, ZMQ_PULL);
    gnuradio_interference_receiver_->set_callback([this](const uint8_t* data, size_t len) {
        RCLCPP_DEBUG(this->get_logger(), "GNURadio interference recv [%zu bytes]", len);
        RefereeLogger::instance().log("ZMQ_RX_INTERFERENCE", data, len);
        zmq_parser_.parse(zmq_interference_stream_, data, len);
    });
    gnuradio_interference_receiver_->start();

    // 雷达坐标订阅
    radar_map_data_sub_ = this->create_subscription<radar_interfaces::msg::RadarMapData>(
        "referee/radar_map_data", qos,
        [this](const radar_interfaces::msg::RadarMapData::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(radar_map_mutex_);
            radar_map_data_.opponent_hero_position_x      = msg->opponent_hero_position_x;
            radar_map_data_.opponent_hero_position_y      = msg->opponent_hero_position_y;
            radar_map_data_.opponent_engineer_position_x  = msg->opponent_engineer_position_x;
            radar_map_data_.opponent_engineer_position_y  = msg->opponent_engineer_position_y;
            radar_map_data_.opponent_infantry_3_position_x = msg->opponent_infantry_3_position_x;
            radar_map_data_.opponent_infantry_3_position_y = msg->opponent_infantry_3_position_y;
            radar_map_data_.opponent_infantry_4_position_x = msg->opponent_infantry_4_position_x;
            radar_map_data_.opponent_infantry_4_position_y = msg->opponent_infantry_4_position_y;
            radar_map_data_.opponent_aerial_position_x    = msg->opponent_aerial_position_x;
            radar_map_data_.opponent_aerial_position_y    = msg->opponent_aerial_position_y;
            radar_map_data_.opponent_sentry_position_x    = msg->opponent_sentry_position_x;
            radar_map_data_.opponent_sentry_position_y    = msg->opponent_sentry_position_y;
            radar_map_data_.ally_hero_position_x          = msg->ally_hero_position_x;
            radar_map_data_.ally_hero_position_y          = msg->ally_hero_position_y;
            radar_map_data_.ally_engineer_position_x      = msg->ally_engineer_position_x;
            radar_map_data_.ally_engineer_position_y      = msg->ally_engineer_position_y;
            radar_map_data_.ally_infantry_3_position_x    = msg->ally_infantry_3_position_x;
            radar_map_data_.ally_infantry_3_position_y    = msg->ally_infantry_3_position_y;
            radar_map_data_.ally_infantry_4_position_x    = msg->ally_infantry_4_position_x;
            radar_map_data_.ally_infantry_4_position_y    = msg->ally_infantry_4_position_y;
            radar_map_data_.ally_aerial_position_x        = msg->ally_aerial_position_x;
            radar_map_data_.ally_aerial_position_y        = msg->ally_aerial_position_y;
            radar_map_data_.ally_sentry_position_x        = msg->ally_sentry_position_x;
            radar_map_data_.ally_sentry_position_y        = msg->ally_sentry_position_y;
        });

    // 心跳定时器
    heartbeat_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(heartbeat_ms),
        [this]() { send_difficulty(last_difficulty_level_); });

    // 双倍易伤触发定时器
    trigger_timer_ = this->create_wall_timer(500ms, [this]() {
        if (trigger_state_ == TriggerState::TRIGGERING) {
            execute_trigger();
        }
    });

    // 干扰波密钥翻转定时器（8秒，冷却10秒内交替发送正反序）
    key_flip_timer_ = this->create_wall_timer(8s, [this]() {
        std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
        key_flipped_ = !key_flipped_;
        apply_key_to_cmd();
        RCLCPP_INFO(this->get_logger(), "Key order flipped: %s", key_flipped_ ? "reversed" : "normal");
    });

    RCLCPP_INFO(this->get_logger(), "Referee Comm Node started");
}

RefereeCommNode::~RefereeCommNode() {
    heartbeat_timer_.reset();
    if (gnuradio_info_receiver_) gnuradio_info_receiver_->stop();
    if (gnuradio_interference_receiver_) gnuradio_interference_receiver_->stop();
    if (zmq_sender_) zmq_sender_->stop();
    if (init_thread_.joinable()) init_thread_.join();
}

void RefereeCommNode::send_difficulty(uint8_t difficulty) {
    if (difficulty < 1 || difficulty > 3) return;
    GnuradioDifficultyCmd cmd{difficulty};
    std::lock_guard<std::mutex> lock(sender_mutex_);
    if (zmq_sender_) {
        zmq_sender_->send(reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd));
        RefereeLogger::instance().log("ZMQ_TX", reinterpret_cast<const uint8_t*>(&cmd), sizeof(cmd));
        RCLCPP_INFO(this->get_logger(), "Sent difficulty command to GNURadio: %u", difficulty);
    }
}

void RefereeCommNode::notify_difficulty_change(uint8_t difficulty) {
    if (difficulty < 1 || difficulty > 3) return;
    if (difficulty == last_difficulty_level_) return;
    if (difficulty > last_difficulty_level_) {
        std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
        radar_cmd_data_.password_cmd = 0;
        key_flipped_ = false;
        apply_key_to_cmd();
        key_flip_timer_->reset();
        RCLCPP_INFO(this->get_logger(), "Difficulty increased %u -> %u, reset password_cmd & key order", last_difficulty_level_, difficulty);
    }
    last_difficulty_level_ = difficulty;
    send_difficulty(difficulty);
}

// ===== 双倍易伤触发逻辑 =====

void RefereeCommNode::on_game_status_update(uint8_t game_progress, uint16_t stage_remain_time) {
    std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
    // 比赛重置：重置雷达发送计数器和触发状态
    if (game_progress == 3) {
        radar_cmd_value_ = 0;
        memset(&radar_cmd_data_, 0, sizeof(radar_cmd_data_));
        trigger_state_ = TriggerState::IDLE;
        fire_state_ = false;
        std_msgs::msg::Bool fire_msg;
        fire_msg.data = false;
        fire_cmd_pub_->publish(fire_msg);
    }
    stage_remain_time_ = stage_remain_time;
    check_trigger_on_game_status();
    update_fire_flag();
}

void RefereeCommNode::on_game_robot_hp_update(uint16_t base_hp) {
    std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
    base_hp_ = base_hp;
    check_trigger_on_hp();
    update_fire_flag();
}

void RefereeCommNode::on_dart_info_update(uint8_t selected_target, uint8_t dart_remaining_time) {
    std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
    last_dart_target_ = dart_target_;
    dart_target_ = selected_target;
    this->dart_remaining_time_ = dart_remaining_time;
    check_trigger_on_dart();
    update_fire_flag();
}

void RefereeCommNode::on_radar_info_update(uint8_t count_remaining, uint8_t is_active) {
    std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
    dv_count_remaining_ = count_remaining;
    dv_is_active_ = is_active;
}

void RefereeCommNode::check_trigger_on_game_status() {
    if (trigger_state_ != TriggerState::IDLE) return;
    if (dv_is_active_ != 0) return;
    if ((dv_count_remaining_ >= 2 && stage_remain_time_ < time_threshold_1_) ||
        (dv_count_remaining_ >= 1 && stage_remain_time_ < time_threshold_2_)) {
        radar_cmd_value_++;
        radar_cmd_data_.radar_cmd = radar_cmd_value_;
        trigger_state_ = TriggerState::TRIGGERING;
        RCLCPP_INFO(this->get_logger(), "Double vulnerability triggered by time: remain=%us, count=%u, cmd=%u",
                    stage_remain_time_, dv_count_remaining_, radar_cmd_value_);
    }
}

void RefereeCommNode::check_trigger_on_hp() {
    if (trigger_state_ != TriggerState::IDLE) return;
    if (dv_is_active_ != 0) return;
    if ((dv_count_remaining_ >= 2 && base_hp_ <= hp_threshold_1_) ||
        (dv_count_remaining_ >= 1 && base_hp_ <= hp_threshold_2_)) {
        radar_cmd_value_++;
        radar_cmd_data_.radar_cmd = radar_cmd_value_;
        trigger_state_ = TriggerState::TRIGGERING;
        RCLCPP_INFO(this->get_logger(), "Double vulnerability triggered by HP: base_hp=%u, count=%u, cmd=%u",
                    base_hp_, dv_count_remaining_, radar_cmd_value_);
    }
}

void RefereeCommNode::check_trigger_on_dart() {
    if (trigger_state_ != TriggerState::IDLE) return;
    if (dv_is_active_ != 0) return;

    if (dart_remaining_time_ > 0) {
        radar_cmd_value_++;
        radar_cmd_data_.radar_cmd = radar_cmd_value_;
        trigger_state_ = TriggerState::TRIGGERING;
        RCLCPP_INFO(this->get_logger(), "Double vulnerability triggered by dart: dart_remaining_time=%u, count=%u, cmd=%u",
                    dart_remaining_time_, dv_count_remaining_, radar_cmd_value_);
    }
}

void RefereeCommNode::execute_trigger() {
    std::lock_guard<std::mutex> lock(radar_cmd_mutex_);
    // 终止条件：双倍易伤已生效
    if (dv_is_active_ == 1) {
        RCLCPP_INFO(this->get_logger(), "Double vulnerability trigger complete (active=%u, remain=%u, cmd=%u)",
                    dv_is_active_, dv_count_remaining_, radar_cmd_value_);
        trigger_state_ = TriggerState::IDLE;
        return;
    }
    // 触发中：保持 radar_cmd = radar_cmd_value_（单增，不归零）
    radar_cmd_data_.radar_cmd = radar_cmd_value_;
    RCLCPP_INFO(this->get_logger(), "Triggering double vulnerability: radar_cmd=%u", radar_cmd_data_.radar_cmd);
}

void RefereeCommNode::apply_key_to_cmd() {
    // 调用前需已持有 radar_cmd_mutex_
    if (key_flipped_) {
        radar_cmd_data_.password_1 = raw_key_[5];
        radar_cmd_data_.password_2 = raw_key_[4];
        radar_cmd_data_.password_3 = raw_key_[3];
        radar_cmd_data_.password_4 = raw_key_[2];
        radar_cmd_data_.password_5 = raw_key_[1];
        radar_cmd_data_.password_6 = raw_key_[0];
    } else {
        radar_cmd_data_.password_1 = raw_key_[0];
        radar_cmd_data_.password_2 = raw_key_[1];
        radar_cmd_data_.password_3 = raw_key_[2];
        radar_cmd_data_.password_4 = raw_key_[3];
        radar_cmd_data_.password_5 = raw_key_[4];
        radar_cmd_data_.password_6 = raw_key_[5];
    }
}

// ===== Fire Flag =====

void RefereeCommNode::update_fire_flag() {
    bool new_fire = (dart_target_ == 4) ||
                    (stage_remain_time_ < time_threshold_1_) ||
                    (base_hp_ <= hp_threshold_1_);
    if (new_fire != fire_state_) {
        fire_state_ = new_fire;
        std_msgs::msg::Bool msg;
        msg.data = fire_state_;
        fire_cmd_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Fire flag: %s (target=%u, time=%u, hp=%u)",
                    fire_state_ ? "ON" : "OFF", dart_target_, stage_remain_time_, base_hp_);
    }
}

// ===== 多机通信：发送敌方坐标 =====

void RefereeCommNode::send_com_opponent_position_impl(const radar_map_robot_data_t& data) {
    com_opponent_position_t pos{};
    memcpy(&pos, &data, sizeof(pos));
    for (auto target : com_targets_) {
        Ref_Mult_Comunicate(target, Com_ID_opponent_position,
                            reinterpret_cast<uint8_t*>(&pos), sizeof(pos));
    }
    RCLCPP_INFO(this->get_logger(), "Sent opponent position to allies via multi-communicate");
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RefereeCommNode>());
    rclcpp::shutdown();
    return 0;
}
