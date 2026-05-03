#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "aerial_interfaces/msg/aerial_pos.hpp"
#include "aerial_interfaces/msg/gimbal_cmd.hpp"
#include "aerial_interfaces/msg/gimbal_fb.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "serial/boost_asio.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tool/drv_cmd_com.h"
#include "tool/visual_data.h"

class SerialNode : public rclcpp::Node {
public:
    SerialNode();
    ~SerialNode();

private:
    void handleAerialPos(const aerial_interfaces::msg::AerialPos::SharedPtr msg);
    void handleGimbalCmd(const aerial_interfaces::msg::GimbalCmd::SharedPtr msg);
    void sendLoop();
    void receiveLoop();
    void publishTf(double yaw_deg, double pitch_deg, const rclcpp::Time& stamp);
    void updateControlCommand();
    void applyGimbalCmd();
    void applyAerialPos();
    void applyScan();
    void applyManualControl();
    void manualInputLoop();
    void handleManualGimbalCmd(const aerial_interfaces::msg::GimbalCmd::SharedPtr msg);
    bool isGimbalCmdValid(const rclcpp::Time& now) const;
    bool isAerialPosValid(const rclcpp::Time& now) const;

    BoostAsio boost_asio_;
    rt_device_t serial_device_{nullptr};
    Ctrl_info_t ctrl_info_{};
    Feedback_info_t feedback_info_{};
    char tx_buffer_[256]{};

    rclcpp::Subscription<aerial_interfaces::msg::GimbalCmd>::SharedPtr gimbal_cmd_sub_;
    rclcpp::Subscription<aerial_interfaces::msg::GimbalCmd>::SharedPtr manual_cmd_sub_;
    rclcpp::Subscription<aerial_interfaces::msg::AerialPos>::SharedPtr aerial_pos_sub_;
    rclcpp::Publisher<aerial_interfaces::msg::GimbalFb>::SharedPtr gimbal_fb_pub_;
    rclcpp::TimerBase::SharedPtr send_timer_;
    rclcpp::TimerBase::SharedPtr receive_timer_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    geometry_msgs::msg::TransformStamped transform_stamped_;
    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::string port_name_;
    int baud_rate_{115200};
    double timestamp_offset_;

    std::string aerial_pos_frame_;
    std::string gimbal_frame_;

    bool has_gimbal_cmd_{false};
    bool has_aerial_pos_{false};

    double gimbal_cmd_timeout_s_{0.2};
    double aerial_pos_timeout_s_{0.2};
    double tf_timeout_s_{0.1};

    bool gimbal_cmd_tracking_{false};
    bool gimbal_cmd_tentative_{false};
    double gimbal_cmd_yaw_deg_{0.0};
    double gimbal_cmd_pitch_deg_{0.0};
    rclcpp::Time last_gimbal_cmd_time_;

    geometry_msgs::msg::PointStamped aerial_pos_gimbal_;
    rclcpp::Time last_aerial_pos_time_;

    double yaw_min_deg_{0.0};
    double yaw_max_deg_{120.0};
    double pitch_min_deg_{5.0};
    double pitch_max_deg_{50.0};

    double scan_yaw_min_deg_{0.0};
    double scan_yaw_max_deg_{120.0};
    double scan_pitch_min_deg_{5.0};
    double scan_pitch_max_deg_{50.0};

    double scan_step_yaw_deg_{3.0};
    double scan_step_pitch_deg_{3.0};
    double scan_step_interval_s_{0.5};

    double scan_yaw_deg_{0.0};
    double scan_pitch_deg_{0.0};
    int scan_yaw_dir_{1};
    int scan_pitch_dir_{1};
    rclcpp::Time last_scan_step_time_;

    bool manual_control_enable_{false};
    double manual_yaw_init_deg_{0.0};
    double manual_pitch_init_deg_{0.0};
    double manual_yaw_step_deg_{3.0};
    double manual_pitch_step_deg_{3.0};

    double manual_yaw_deg_{0.0};
    double manual_pitch_deg_{0.0};

    std::atomic<bool> stop_manual_input_{false};
    std::thread manual_input_thread_;
    std::mutex manual_mutex_;
};