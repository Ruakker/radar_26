// Copyright Chen Jun 2023. Licensed under the MIT License.
//
// Additional modifications and features by Chengfu Zou, Labor. Licensed under
// Apache License 2.0.
//
// Copyright (C) FYT Vision Group. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ARMOR_SOLVER_SOLVER_NODE_HPP_
#define ARMOR_SOLVER_SOLVER_NODE_HPP_

// ros2
#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
// std
#include <memory>
#include <string>
#include <vector>
// project
#include "armor_solver/armor_solver.hpp"
#include "armor_solver/armor_tracker.hpp"
#include "aerial_interfaces/msg/armors.hpp"
#include "aerial_interfaces/msg/measurement.hpp"
#include "aerial_interfaces/msg/target.hpp"
#include "aerial_interfaces/msg/gimbal_cmd.hpp"

namespace armor_solver {
using tf2_filter = tf2_ros::MessageFilter<aerial_interfaces::msg::Armors>;
class ArmorSolverNode : public rclcpp::Node {
   public:
    explicit ArmorSolverNode(const rclcpp::NodeOptions &options);

   private:
    void armorsCallback(const aerial_interfaces::msg::Armors::SharedPtr armors_ptr);

    void initMarkers() noexcept;

    void publishMarkers(const aerial_interfaces::msg::Target &target_msg,
                        const aerial_interfaces::msg::GimbalCmd &gimbal_cmd) noexcept;

    void gun2gimbal(aerial_interfaces::msg::GimbalCmd &gimbal_cmd);
    bool debug_mode_;

    // The time when the last message was received
    rclcpp::Time last_time_;
    double dt_;

    // Armor tracker
    double lost_time_thres_;
    double tracking_thres_;
    double min_position_diff_;

    double ekf_t_;
    std::shared_ptr<RobotStateEKF> ekf_;

    std::unique_ptr<Tracker> tracker_;

    // Armor Solver
    double last_yaw_;
    double last_pitch_;
    std::unique_ptr<Solver> solver_;

    // gun2gimbal offset
    double common_pitch_offset_, common_yaw_offset_;

    // Subscriber with tf2 message_filter
    std::string target_frame_;
    std::string gimbal_frame_;
    std::string gun_frame_;
    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
    message_filters::Subscriber<aerial_interfaces::msg::Armors> armors_sub_;
    aerial_interfaces::msg::Target armor_target_;
    std::shared_ptr<tf2_filter> tf2_filter_;

    tf2::Quaternion q_gimbal_to_gun_;
    bool has_gimbal_to_gun_tf_{false};

    // Measurement publisher
    rclcpp::Publisher<aerial_interfaces::msg::Measurement>::SharedPtr measure_pub_;

    // Publisher
    rclcpp::Publisher<aerial_interfaces::msg::Target>::SharedPtr target_pub_;
    rclcpp::Publisher<aerial_interfaces::msg::GimbalCmd>::SharedPtr gimbal_pub_;
    rclcpp::TimerBase::SharedPtr pub_timer_;
    void timerCallback();

    // Visualization marker publisher
    visualization_msgs::msg::Marker position_marker_;
    visualization_msgs::msg::Marker linear_v_marker_;
    visualization_msgs::msg::Marker trajectory_marker_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace armor_solver

#endif  // ARMOR_SOLVER_SOLVER_NODE_HPP_
