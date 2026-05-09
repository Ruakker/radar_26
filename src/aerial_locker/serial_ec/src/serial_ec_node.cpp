#include "serial/serial_ec_node.hpp"

#include <rmw/qos_profiles.h>
#include <sys/stat.h>

#include <chrono>
#include <cmath>
#include <cctype>
#include <functional>
#include <memory>
#include <mutex>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <fcntl.h>

#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std::chrono_literals;

namespace {
void FeedbackCallback(void* data) {
    (void)data;  // Placeholder callback; data is published in the receive loop.
}
}  // namespace

SerialNode::SerialNode() : Node("serial_ec"), tf_buffer_(this->get_clock()) {
    RCLCPP_INFO(this->get_logger(), "serial_ec_node initialized");

    port_name_ = this->declare_parameter<std::string>("port_name", "/dev/ttyUSB0");
    baud_rate_ = this->declare_parameter<int>("baud_rate", 115200);
    timestamp_offset_ = this->declare_parameter<double>("timestamp_offset", 0.0);

    aerial_pos_frame_ = this->declare_parameter<std::string>("aerial_pos_frame", "odom");
    gimbal_frame_ = this->declare_parameter<std::string>("gimbal_frame", "gimbal_link");

    gimbal_cmd_timeout_s_ = this->declare_parameter<double>("gimbal_cmd_timeout", 0.2);
    aerial_pos_timeout_s_ = this->declare_parameter<double>("aerial_pos_timeout", 0.2);
    tf_timeout_s_ = this->declare_parameter<double>("tf_timeout", 0.1);

    yaw_min_deg_ = this->declare_parameter<double>("yaw_min_deg", 0.0);
    yaw_max_deg_ = this->declare_parameter<double>("yaw_max_deg", 120.0);
    pitch_min_deg_ = this->declare_parameter<double>("pitch_min_deg", 3.0);
    pitch_max_deg_ = this->declare_parameter<double>("pitch_max_deg", 59.0);

    scan_yaw_min_deg_ = this->declare_parameter<double>("scan_yaw_min_deg", 0.0);
    scan_yaw_max_deg_ = this->declare_parameter<double>("scan_yaw_max_deg", 120.0);
    scan_pitch_min_deg_ = this->declare_parameter<double>("scan_pitch_min_deg", 3.0);
    scan_pitch_max_deg_ = this->declare_parameter<double>("scan_pitch_max_deg", 59.0);
    scan_step_yaw_deg_ = this->declare_parameter<double>("scan_step_yaw_deg", 3.0);
    scan_step_pitch_deg_ = this->declare_parameter<double>("scan_step_pitch_deg", 3.0);
    scan_step_interval_s_ = this->declare_parameter<double>("scan_step_interval_s", 0.5);
    if (scan_yaw_min_deg_ > scan_yaw_max_deg_) {
        RCLCPP_WARN(this->get_logger(),
                    "scan_yaw_min_deg is greater than scan_yaw_max_deg; swapping values");
        std::swap(scan_yaw_min_deg_, scan_yaw_max_deg_);
    }
    if (scan_pitch_min_deg_ > scan_pitch_max_deg_) {
        RCLCPP_WARN(this->get_logger(),
                    "scan_pitch_min_deg is greater than scan_pitch_max_deg; swapping values");
        std::swap(scan_pitch_min_deg_, scan_pitch_max_deg_);
    }

    manual_control_enable_ = this->declare_parameter<bool>("manual_control_enable", false);
    manual_yaw_init_deg_ = this->declare_parameter<double>("manual_yaw_init_deg", 60.0);
    manual_pitch_init_deg_ = this->declare_parameter<double>("manual_pitch_init_deg", 30.0);
    manual_yaw_step_deg_ = this->declare_parameter<double>("manual_yaw_step_deg", 3.0);
    manual_pitch_step_deg_ = this->declare_parameter<double>("manual_pitch_step_deg", 3.0);

    last_gimbal_cmd_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    last_aerial_pos_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    last_scan_step_time_ = this->now();
    scan_yaw_deg_ = scan_yaw_min_deg_;
    scan_pitch_deg_ = scan_pitch_min_deg_;

    manual_yaw_deg_ = manual_yaw_init_deg_;
    manual_pitch_deg_ = manual_pitch_init_deg_;
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    struct stat buffer {};
    if (stat(port_name_.c_str(), &buffer) != 0) {
        RCLCPP_FATAL(this->get_logger(), "Serial device not found: %s", port_name_.c_str());
        throw std::runtime_error("Serial device not found");
    }

    if (!boost_asio_.Init(port_name_, static_cast<uint64_t>(baud_rate_))) {
        RCLCPP_FATAL(this->get_logger(), "Serial initialization failed");
        throw std::runtime_error("Serial initialization failed");
    }

    auto native_handle = boost_asio_.serial_port.lowest_layer().native_handle();
    serial_device_ = (rt_device_t)(intptr_t)native_handle;
    RCLCPP_INFO(this->get_logger(), "Serial port opened, fd: %d", static_cast<int>(native_handle));

    Attach_SendCmd(serial_device_, CMD_ID_CTRL_INFO, TRANS_FOREVER, 1, sizeof(Ctrl_info_t),
                   &ctrl_info_);
    Attach_Receive_callback(CMD_ID_FEEDBACK_INFO, sizeof(Feedback_info_t), &feedback_info_,
                            FeedbackCallback);

    auto qos = rclcpp::SensorDataQoS();

    gimbal_cmd_sub_ = this->create_subscription<aerial_interfaces::msg::GimbalCmd>(
        "/armor_solver/gimbal_cmd", qos,
        std::bind(&SerialNode::handleGimbalCmd, this, std::placeholders::_1));
    if (manual_control_enable_) {
        manual_cmd_sub_ = this->create_subscription<aerial_interfaces::msg::GimbalCmd>(
            "/manual_gimbal_cmd", qos,
            std::bind(&SerialNode::handleManualGimbalCmd, this, std::placeholders::_1));
    }
    aerial_pos_sub_ = this->create_subscription<aerial_interfaces::msg::AerialPos>(
        "/aerial_pos", qos, std::bind(&SerialNode::handleAerialPos, this, std::placeholders::_1));
    gimbal_fb_pub_ = this->create_publisher<aerial_interfaces::msg::GimbalFb>("gimbal_fb", qos);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    send_timer_ = this->create_wall_timer(1ms, std::bind(&SerialNode::sendLoop, this));
    receive_timer_ = this->create_wall_timer(1ms, std::bind(&SerialNode::receiveLoop, this));

    if (manual_control_enable_) {
        if (isatty(fileno(stdin))) {
            manual_input_thread_ = std::thread(&SerialNode::manualInputLoop, this);
            RCLCPP_INFO(this->get_logger(), "manual control enabled: WASD to adjust gimbal");
        } else {
            RCLCPP_WARN(this->get_logger(),
                        "manual control enabled but stdin is not a TTY; "
                        "use /manual_gimbal_cmd to adjust gimbal");
        }
    }

    RCLCPP_INFO(this->get_logger(), "serial_ec_node initialization complete");
}

SerialNode::~SerialNode() {
    stop_manual_input_.store(true);
    if (manual_input_thread_.joinable()) {
        manual_input_thread_.join();
    }
}

void SerialNode::handleGimbalCmd(const aerial_interfaces::msg::GimbalCmd::SharedPtr msg) {
    gimbal_cmd_yaw_deg_ = msg->yaw / M_PI * 180.0;
    gimbal_cmd_pitch_deg_ = msg->pitch / M_PI * 180.0;
    gimbal_cmd_tracking_ = msg->tracking;
    gimbal_cmd_tentative_ = msg->tentative;
    last_gimbal_cmd_time_ = this->now();
    has_gimbal_cmd_ = true;
}

void SerialNode::handleManualGimbalCmd(const aerial_interfaces::msg::GimbalCmd::SharedPtr msg) {
    const double yaw_deg = msg->yaw / M_PI * 180.0;
    const double pitch_deg = msg->pitch / M_PI * 180.0;
    {
        std::lock_guard<std::mutex> lock(manual_mutex_);
        manual_yaw_deg_ = yaw_deg;
        manual_pitch_deg_ = pitch_deg;
    }
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,
                         "manual cmd: yaw=%.2f deg, pitch=%.2f deg", yaw_deg, pitch_deg);
}

void SerialNode::handleAerialPos(const aerial_interfaces::msg::AerialPos::SharedPtr msg) {
    geometry_msgs::msg::PointStamped in;
    in.header = msg->header;
    in.point = msg->enemy_position;

    if (in.header.stamp.sec == 0 && in.header.stamp.nanosec == 0) {
        RCLCPP_WARN(this->get_logger(), "aerial_pos timestamp is invalid; using current time");
        in.header.stamp = this->now();
    }
    if (in.header.frame_id.empty()) {
        RCLCPP_ERROR(this->get_logger(), "aerial_pos frame_id is empty; cannot transform");
        return;
    }

    try {
        aerial_pos_gimbal_ =
            tf_buffer_.transform(in, gimbal_frame_, tf2::durationFromSec(tf_timeout_s_));
        last_aerial_pos_time_ = this->now();
        has_aerial_pos_ = true;
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "aerial_pos transform failed: %s", ex.what());
    }
}

void SerialNode::sendLoop() {
    updateControlCommand();
    RCLCPP_INFO(this->get_logger(), "SEND: %f %f %u", -ctrl_info_.ctrl_yaw_angle,
                -ctrl_info_.ctrl_pitch_angle, ctrl_info_.fire);
    Send_Cmd_Packet(serial_device_, tx_buffer_, sizeof(tx_buffer_), 0);
}

void SerialNode::updateControlCommand() {
    const auto now = this->now();
    ctrl_info_.fire = 1;
    if (manual_control_enable_) {
        applyManualControl();
        return;
    }
    if (isGimbalCmdValid(now)) {
        applyGimbalCmd();
        return;
    }
    if (isAerialPosValid(now)) {
        applyAerialPos();
        return;
    }
    applyScan();

    if (ctrl_info_.ctrl_yaw_angle < yaw_min_deg_) {
        ctrl_info_.ctrl_yaw_angle = static_cast<float>(yaw_min_deg_);
        RCLCPP_WARN(this->get_logger(), "Yaw angle %f over range! limited to min: %f",
                    ctrl_info_.ctrl_yaw_angle, yaw_min_deg_);
    } else if (ctrl_info_.ctrl_yaw_angle > yaw_max_deg_) {
        ctrl_info_.ctrl_yaw_angle = static_cast<float>(yaw_max_deg_);
        RCLCPP_WARN(this->get_logger(), "Yaw angle %f over range! limited to max: %f",
                    ctrl_info_.ctrl_yaw_angle, yaw_max_deg_);
    }

    if (ctrl_info_.ctrl_pitch_angle < pitch_min_deg_) {
        ctrl_info_.ctrl_pitch_angle = static_cast<float>(pitch_min_deg_);
        RCLCPP_WARN(this->get_logger(), "Pitch angle %f over range! limited to min: %f",
                    ctrl_info_.ctrl_pitch_angle, pitch_min_deg_);
    } else if (ctrl_info_.ctrl_pitch_angle > pitch_max_deg_) {
        ctrl_info_.ctrl_pitch_angle = static_cast<float>(pitch_max_deg_);
        RCLCPP_WARN(this->get_logger(), "Pitch angle %f over range! limited to max: %f",
                    ctrl_info_.ctrl_pitch_angle, pitch_max_deg_);
    }
}

void SerialNode::applyManualControl() {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    {
        std::lock_guard<std::mutex> lock(manual_mutex_);
        yaw_deg = manual_yaw_deg_;
        pitch_deg = manual_pitch_deg_;
    }

    if (yaw_deg < yaw_min_deg_) {
        yaw_deg = yaw_min_deg_;
    } else if (yaw_deg > yaw_max_deg_) {
        yaw_deg = yaw_max_deg_;
    }

    if (pitch_deg < pitch_min_deg_) {
        pitch_deg = pitch_min_deg_;
    } else if (pitch_deg > pitch_max_deg_) {
        pitch_deg = pitch_max_deg_;
    }

    {
        std::lock_guard<std::mutex> lock(manual_mutex_);
        manual_yaw_deg_ = yaw_deg;
        manual_pitch_deg_ = pitch_deg;
    }

    ctrl_info_.ctrl_yaw_angle = static_cast<float>(yaw_deg);
    ctrl_info_.ctrl_pitch_angle = static_cast<float>(pitch_deg);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 200,
                         "manual angle: yaw=%.2f deg, pitch=%.2f deg", yaw_deg, pitch_deg);
}
bool SerialNode::isGimbalCmdValid(const rclcpp::Time& now) const {
    if (!has_gimbal_cmd_) {
        return false;
    }
    if ((now - last_gimbal_cmd_time_).seconds() > gimbal_cmd_timeout_s_) {
        return false;
    }
    return gimbal_cmd_tracking_;
}

bool SerialNode::isAerialPosValid(const rclcpp::Time& now) const {
    if (!has_aerial_pos_) {
        return false;
    }
    if ((now - last_aerial_pos_time_).seconds() > aerial_pos_timeout_s_) {
        return false;
    }
    return true;
}

void SerialNode::applyGimbalCmd() {
    ctrl_info_.ctrl_yaw_angle = -static_cast<float>(gimbal_cmd_yaw_deg_);
    ctrl_info_.ctrl_pitch_angle = -static_cast<float>(gimbal_cmd_pitch_deg_);
    scan_yaw_deg_ = -gimbal_cmd_yaw_deg_;
    scan_pitch_deg_ = -gimbal_cmd_pitch_deg_;
}

void SerialNode::applyAerialPos() {
    const auto& p = aerial_pos_gimbal_.point;
    const double yaw = std::atan2(p.y, p.x) * 180.0 / M_PI;
    const double pitch = std::atan2(p.z, std::hypot(p.x, p.y)) * 180.0 / M_PI;
    ctrl_info_.ctrl_yaw_angle = static_cast<float>(yaw);
    ctrl_info_.ctrl_pitch_angle = static_cast<float>(pitch);
}

void SerialNode::applyScan() {
    const auto now = this->now();

    if (gimbal_cmd_tentative_) {
        return;
    }

    double elapsed = (now - last_scan_step_time_).seconds();
    if (elapsed >= scan_step_interval_s_) {
        last_scan_step_time_ = now;
        scan_yaw_deg_ += scan_yaw_dir_ * scan_step_yaw_deg_;
        scan_pitch_deg_ += scan_pitch_dir_ * scan_step_pitch_deg_;

        if (scan_yaw_deg_ >= scan_yaw_max_deg_) {
            scan_yaw_deg_ = scan_yaw_max_deg_;
            scan_yaw_dir_ = -1;
        } else if (scan_yaw_deg_ <= scan_yaw_min_deg_) {
            scan_yaw_deg_ = scan_yaw_min_deg_;
            scan_yaw_dir_ = 1;
        }

        if (scan_pitch_deg_ >= scan_pitch_max_deg_) {
            scan_pitch_deg_ = scan_pitch_max_deg_;
            scan_pitch_dir_ = -1;
        } else if (scan_pitch_deg_ <= scan_pitch_min_deg_) {
            scan_pitch_deg_ = scan_pitch_min_deg_;
            scan_pitch_dir_ = 1;
        }
    }

    ctrl_info_.ctrl_yaw_angle = static_cast<float>(scan_yaw_deg_);
    ctrl_info_.ctrl_pitch_angle = static_cast<float>(scan_pitch_deg_);
}

void SerialNode::manualInputLoop() {
    const int fd = fileno(stdin);
    if (fd < 0) {
        RCLCPP_WARN(this->get_logger(), "manual input unavailable: stdin invalid");
        return;
    }

    termios old_tio {};
    if (tcgetattr(fd, &old_tio) != 0) {
        RCLCPP_WARN(this->get_logger(), "manual input unavailable: tcgetattr failed");
        return;
    }

    termios new_tio = old_tio;
    new_tio.c_lflag &= static_cast<unsigned int>(~(ICANON | ECHO));
    new_tio.c_cc[VMIN] = 0;
    new_tio.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSANOW, &new_tio);

    const int old_flags = fcntl(fd, F_GETFL, 0);
    if (old_flags >= 0) {
        fcntl(fd, F_SETFL, old_flags | O_NONBLOCK);
    }

    while (!stop_manual_input_.load()) {
        char c = 0;
        const ssize_t n = read(fd, &c, 1);
        if (n > 0) {
            c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            std::lock_guard<std::mutex> lock(manual_mutex_);
            switch (c) {
                case 'w':
                    manual_pitch_deg_ += manual_pitch_step_deg_;
                    break;
                case 's':
                    manual_pitch_deg_ -= manual_pitch_step_deg_;
                    break;
                case 'a':
                    manual_yaw_deg_ += manual_yaw_step_deg_;
                    break;
                case 'd':
                    manual_yaw_deg_ -= manual_yaw_step_deg_;
                    break;
                default:
                    break;
            }
        }
        std::this_thread::sleep_for(10ms);
    }

    tcsetattr(fd, TCSANOW, &old_tio);
    if (old_flags >= 0) {
        fcntl(fd, F_SETFL, old_flags);
    }
}

void SerialNode::receiveLoop() {
    if (!boost_asio_.Read()) {
        return;
    }
    const auto& data = boost_asio_.GetReadBuffer();
    if (data.empty()) {
        return;
    }

    auto parsed = Receive_Handle(const_cast<unsigned char*>(data.data()),
                                 static_cast<unsigned short>(data.size()));
    if (parsed > 0) {
        RCLCPP_INFO(this->get_logger(), "RECV: %f %f", -feedback_info_.feedback_yaw_angle,
                    -feedback_info_.feedback_pitch_angle);
        aerial_interfaces::msg::GimbalFb fb_msg;
        fb_msg.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
        fb_msg.header.frame_id = "gimbal_link";
        publishTf(-feedback_info_.feedback_yaw_angle, -feedback_info_.feedback_pitch_angle,
                  fb_msg.header.stamp);
        fb_msg.yaw = -feedback_info_.feedback_yaw_angle * M_PI / 180.0;
        fb_msg.pitch = -feedback_info_.feedback_pitch_angle * M_PI / 180.0;
        gimbal_fb_pub_->publish(fb_msg);
    }

    boost_asio_.Consume(data.size());
}

void SerialNode::publishTf(double yaw_deg, double pitch_deg, const rclcpp::Time& stamp) {
    tf2::Quaternion q;
    q.setRPY(0.0, pitch_deg * M_PI / 180.0, yaw_deg * M_PI / 180.0);

    transform_stamped_.header.stamp = stamp;
    transform_stamped_.header.frame_id = "odom";
    transform_stamped_.child_frame_id = "gimbal_link";
    transform_stamped_.transform.translation.x = 0.0;
    transform_stamped_.transform.translation.y = 0.0;
    transform_stamped_.transform.translation.z = 0.0;
    transform_stamped_.transform.rotation = tf2::toMsg(q);

    tf_broadcaster_->sendTransform(transform_stamped_);
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SerialNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}