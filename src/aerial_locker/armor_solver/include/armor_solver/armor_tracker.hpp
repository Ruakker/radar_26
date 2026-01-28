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

#ifndef ARMOR_SOLVER_TRACKER_HPP_
#define ARMOR_SOLVER_TRACKER_HPP_

// std
#include <memory>
#include <string>
// ros2
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
// third party
#include <Eigen/Eigen>
// project
#include "armor_solver/motion_model.hpp"
#include "aerial_interfaces/msg/armors.hpp"
#include "aerial_interfaces/msg/target.hpp"
#include "utils/math/extended_kalman_filter.hpp"

namespace armor_solver {

class Tracker {
   public:
    Tracker(std::weak_ptr<rclcpp::Node> n);

    using Armors = aerial_interfaces::msg::Armors;
    using Armor = aerial_interfaces::msg::Armor;

    void init(const Armors::SharedPtr &armors_msg) noexcept;

    void update(const Armors::SharedPtr &armors_msg) noexcept;

    enum State {
        LOST,
        DETECTING,
        TRACKING,
        TEMP_LOST,
    } tracker_state;

    std::shared_ptr<RobotStateEKF> ekf;

    int tracking_thres;
    int lost_thres;
    double min_position_diff;

    Armor tracked_armor;
    Eigen::VectorXd measurement;
    Eigen::VectorXd target_state;

   private:
    void initEKF(const Armor &a) noexcept;

    int detect_count_;
    int lost_count_;
    double last_yaw_;

    std::weak_ptr<rclcpp::Node> node_;
};

}  // namespace armor_solver

#endif  // ARMOR_SOLVER_ARMOR_TRACKER_HPP_
