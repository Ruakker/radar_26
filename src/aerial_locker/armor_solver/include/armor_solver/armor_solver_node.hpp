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
#include <rclcpp/rclcpp.hpp>
// std
#include <memory>
#include <string>
#include <vector>
// project
#include "armor_solver/armor_solver.hpp"
#include "armor_solver/armor_tracker.hpp"
#include "aerial_interfaces/msg/armor.hpp"
#include "aerial_interfaces/msg/gimbal_cmd.hpp"
#include "aerial_interfaces/msg/gimbal_fb.hpp"
#include "aerial_interfaces/msg/measurement.hpp"
#include "aerial_interfaces/msg/target.hpp"

namespace armor_solver {

class ArmorSolverNode : public rclcpp::Node {
   public:
    explicit ArmorSolverNode(const rclcpp::NodeOptions &options);

   private:
    void armorCallback(const aerial_interfaces::msg::Armor::SharedPtr armor_ptr);
    void gimbalFbCallback(const aerial_interfaces::msg::GimbalFb::SharedPtr fb_ptr);
    void timerCallback();
    rcl_interfaces::msg::SetParametersResult onSetParameters(
        const std::vector<rclcpp::Parameter> &parameters);

    bool debug_mode_;

    // Time tracking
    rclcpp::Time last_time_;
    rclcpp::Time last_ekf_time_;
    bool ekf_time_valid_{false};
    double dt_{0.005};

    // Tracker
    double lost_time_thres_;
    double tracking_thres_;
    std::shared_ptr<RobotStateEKF> ekf_;
    std::unique_ptr<Tracker> tracker_;

    // Solver
    double last_yaw_{0.0};
    double last_pitch_{0.0};
    std::unique_ptr<Solver> solver_;

    // Current gimbal feedback angles
    double current_gimbal_yaw_{0.0};
    double current_gimbal_pitch_{0.0};

    // Prediction delay to compensate system latency (s)
    double prediction_delay_{0.0};

    // Max angular rate (deg/s) as safety ceiling
    double max_rate_{400.0};
    double error_gain_{0.3};  // per-frame error reduction ratio (0~1)
    bool tracking_first_frame_{true};

    // EKF parameters (hot-reloadable)
    double sigma2_q_{0.1};
    double r_{1e-4};

    // Parameter callback handle
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    // Subscriptions
    rclcpp::Subscription<aerial_interfaces::msg::Armor>::SharedPtr armor_sub_;
    rclcpp::Subscription<aerial_interfaces::msg::GimbalFb>::SharedPtr gimbal_fb_sub_;

    // Publishers
    rclcpp::Publisher<aerial_interfaces::msg::Measurement>::SharedPtr measure_pub_;
    rclcpp::Publisher<aerial_interfaces::msg::Target>::SharedPtr target_pub_;
    rclcpp::Publisher<aerial_interfaces::msg::GimbalCmd>::SharedPtr gimbal_pub_;
    rclcpp::TimerBase::SharedPtr pub_timer_;
};

}  // namespace armor_solver

#endif  // ARMOR_SOLVER_SOLVER_NODE_HPP_
