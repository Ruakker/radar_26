// Created by Ruakker
// Maintained by Ruakker
// Copyright (C) HERO Vision Group. All rights reserved.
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

#ifndef ARMOR_SOLVER_SOLVER_HPP_
#define ARMOR_SOLVER_SOLVER_HPP_

// std
#include <memory>
// ros2
#include <angles/angles.h>
#include <tf2/LinearMath/Quaternion.h>

#include <rclcpp/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// 3rd party
#include <Eigen/Dense>
// project
#include "aerial_interfaces/msg/gimbal_cmd.hpp"
#include "aerial_interfaces/msg/target.hpp"

namespace armor_solver {
// Solver class used to solve the gimbal command from tracked target
class Solver {
   public:
    explicit Solver(std::weak_ptr<rclcpp::Node> node);
    // explicit Solver(std::string trajectory_compensator_type, float
    // max_tracking_v_yaw);
    ~Solver() = default;

    // Solve the gimbal command from tracked target
    // Throw: tf2::TransformException if the transform from "odom" to "gun_link"
    // is not available
    aerial_interfaces::msg::GimbalCmd solve(const aerial_interfaces::msg::Target &target_msg,
                                            const rclcpp::Time &current_time,
                                            const tf2::Quaternion &q_gimbal_to_gun);

    // Return degree
    double getYawPalstance(const aerial_interfaces::msg::Target &target) noexcept;

   private:
    void calcYawAndPitch(const Eigen::Vector3d &p, const tf2::Quaternion &q_gimbal_to_gun,
                         double &yaw, double &pitch) const noexcept;
    bool debug_;

    double prediction_delay_;

    std::weak_ptr<rclcpp::Node> node_;
};
}  // namespace armor_solver
#endif  // ARMOR_SOLVER_SOLVER_HPP_
