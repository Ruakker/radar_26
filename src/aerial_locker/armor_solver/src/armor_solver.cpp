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
#include <stdexcept>
// project
#include "armor_solver/armor_solver_node.hpp"

namespace armor_solver {
Solver::Solver(std::weak_ptr<rclcpp::Node> n) : node_(n) {
    auto node = node_.lock();
    debug_ = node->get_parameter("debug").as_bool();
    node.reset();
}

aerial_interfaces::msg::GimbalCmd Solver::solve(double yaw, double pitch,
                                                 const rclcpp::Time &current_time) {
    aerial_interfaces::msg::GimbalCmd gimbal_cmd;
    gimbal_cmd.header.stamp = current_time;
    gimbal_cmd.yaw = angles::normalize_angle(yaw);
    gimbal_cmd.pitch = angles::normalize_angle(pitch);
    return gimbal_cmd;
}

}  // namespace armor_solver
