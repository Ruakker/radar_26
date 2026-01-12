// Created by Chengfu Zou
// Maintained by Chengfu Zou, Labor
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

#include "armor_solver/armor_solver.hpp"
// std
#include <angles/angles.h>

#include <cmath>
#include <cstddef>
#include <stdexcept>
// project
#include "armor_solver/armor_solver_node.hpp"
#include "utils/math/utils.hpp"

namespace armor_solver {
Solver::Solver(std::weak_ptr<rclcpp::Node> n) : node_(n) {
    auto node = node_.lock();

    debug_ = node->get_parameter("debug").as_bool();
    prediction_delay_ = node->declare_parameter("solver.prediction_delay", 0.0);

    node.reset();
}

aerial_interfaces::msg::GimbalCmd Solver::solve(const aerial_interfaces::msg::Target &target,
                                                const rclcpp::Time &current_time,
                                                const tf2::Quaternion &q_gimbal_to_gun) {
    // Get newest parameters
    if (debug_) {
        try {
            auto node = node_.lock();
            prediction_delay_ = node->get_parameter("solver.prediction_delay").as_double();
            node.reset();
        } catch (const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("armor_solver"), "%s", e.what());
        }
    }

    // Use flying time to approximately predict the position of target
    Eigen::Vector3d target_position(target.position.x, target.position.y, target.position.z);

    double dt = (current_time - rclcpp::Time(target.header.stamp)).seconds() + prediction_delay_;
    target_position.x() += dt * target.velocity.x;
    target_position.y() += dt * target.velocity.y;
    target_position.z() += dt * target.velocity.z;

    if (target_position.norm() < 0.1) {
        throw std::runtime_error("No valid armor to shoot");
    }

    // Calculate yaw, pitch, distance
    double yaw, pitch;
    calcYawAndPitch(target_position, q_gimbal_to_gun, yaw, pitch);

    // Initialize gimbal_cmd
    aerial_interfaces::msg::GimbalCmd gimbal_cmd;
    gimbal_cmd.header = target.header;

    gimbal_cmd.yaw = angles::normalize_angle(yaw);
    gimbal_cmd.pitch = pitch;
    gimbal_cmd.distance = target_position.norm();

    return gimbal_cmd;
}

// gimbal
void Solver::calcYawAndPitch(const Eigen::Vector3d &p, const tf2::Quaternion &q_gimbal_to_gun,
                             double &yaw, double &pitch) const noexcept {
    // Calculate gun yaw and pitch
    double gun_yaw = atan2(p.y(), p.x());
    double gun_pitch = atan2(p.z(), p.head(2).norm());

    // Convert to gimbal yaw and pitch
    tf2::Quaternion q_cmd_gun;
    q_cmd_gun.setRPY(0., gun_pitch, gun_yaw);
    tf2::Quaternion q_final_gimbal = q_gimbal_to_gun * q_cmd_gun;
    q_final_gimbal.normalize();

    double roll = 0.;
    tf2::Matrix3x3(q_final_gimbal).getRPY(roll, pitch, yaw);
}

}  // namespace armor_solver
