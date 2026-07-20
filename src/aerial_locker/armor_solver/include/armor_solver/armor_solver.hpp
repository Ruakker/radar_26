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
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>
// project
#include "aerial_interfaces/msg/gimbal_cmd.hpp"

namespace armor_solver {

class Solver {
   public:
    explicit Solver(std::weak_ptr<rclcpp::Node> node);
    ~Solver() = default;

    // Solve the gimbal command from filtered target angles
    aerial_interfaces::msg::GimbalCmd solve(double yaw, double pitch,
                                            const rclcpp::Time &current_time);

   private:
    bool debug_;
    std::weak_ptr<rclcpp::Node> node_;
};

}  // namespace armor_solver
#endif  // ARMOR_SOLVER_SOLVER_HPP_
