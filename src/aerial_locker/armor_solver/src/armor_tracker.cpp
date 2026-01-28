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

#include "armor_solver/armor_tracker.hpp"
// std
#include <cfloat>
#include <memory>
#include <string>
// ros2
#include <Eigen/src/Core/Matrix.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// third party
#include <angles/angles.h>

namespace armor_solver {
Tracker::Tracker(std::weak_ptr<rclcpp::Node> n)
    : tracker_state(LOST),
      measurement(Eigen::VectorXd::Zero(3)),
      target_state(Eigen::VectorXd::Zero(6)),
      detect_count_(0),
      lost_count_(0),
      last_yaw_(0.),
      node_(n) {}

void Tracker::init(const Armors::SharedPtr &armors_msg) noexcept {
    if (armors_msg->armors.empty()) {
        return;
    }

    // Simply choose the armor that is closest to image center
    tracked_armor = armors_msg->armors[0];
    for (const auto &armor : armors_msg->armors) {
        if (armor.distance_to_image_center < tracked_armor.distance_to_image_center) {
            tracked_armor = armor;
        }
    }

    initEKF(tracked_armor);
    RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Init EKF!");

    tracker_state = DETECTING;
}

void Tracker::update(const Armors::SharedPtr &armors_msg) noexcept {
    // EKF predict
    Eigen::VectorXd ekf_prediction = ekf->predict();

    bool matched = false;
    // Use EKF prediction as default target state if no matched armor is found
    target_state = ekf_prediction;

    if (!armors_msg->armors.empty()) {
        matched = true;
        // Find the closest armor with the same id
        std::vector<Armor> same_id_armors;
        auto predicted_position =
            Eigen::Vector3d(ekf_prediction(0), ekf_prediction(2), ekf_prediction(4));
        double min_diff = DBL_MAX;
        Armor diff_tracked_armor;
        for (const auto &armor : armors_msg->armors) {
            // Calculate the difference between the predicted position and
            // the current armor position
            auto p = armor.pose.position;
            Eigen::Vector3d current_position(p.x, p.y, p.z);
            double position_diff = (predicted_position - current_position).norm();
            if (position_diff < min_diff) {
                // Find the closest armor
                min_diff = position_diff;
                tracked_armor = armor;
            }
        }
        if (min_diff > this->min_position_diff) {
            RCLCPP_WARN(rclcpp::get_logger("armor_tracker"),
                        "State wrong! Min position diff: %.2f", min_diff);
            initEKF(tracked_armor);
        } else {
            auto p = tracked_armor.pose.position;
            // Update EKF
            double yaw =
                last_yaw_ + angles::shortest_angular_distance(last_yaw_, std::atan2(p.y, p.x));
            last_yaw_ = yaw;
            double pitch = std::atan2(p.z, std::hypot(p.x, p.y));
            double distance = std::hypot(p.x, p.y, p.z);
            measurement = Eigen::Vector3d(yaw, pitch, distance);
            target_state = ekf->update(measurement);
        }
    }

    // Tracking state machine
    if (tracker_state == DETECTING) {
        if (matched) {
            detect_count_++;
            if (detect_count_ > tracking_thres) {
                detect_count_ = 0;
                tracker_state = TRACKING;
                RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Tracker state: TRACKING");
            }
        } else {
            detect_count_ = 0;
            tracker_state = LOST;
            RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Tracker state: LOST");
        }
    } else if (tracker_state == TRACKING) {
        if (!matched) {
            tracker_state = TEMP_LOST;
            lost_count_++;
            RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Tracker state: TEMP_LOST");
        }
    } else if (tracker_state == TEMP_LOST) {
        if (!matched) {
            lost_count_++;
            if (lost_count_ > lost_thres) {
                lost_count_ = 0;
                tracker_state = LOST;
                RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Tracker state: LOST");
            }
        } else {
            tracker_state = TRACKING;
            lost_count_ = 0;
            RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Tracker state: TRACKING");
        }
    }
}

void Tracker::initEKF(const Armor &a) noexcept {
    double xa = a.pose.position.x;
    double ya = a.pose.position.y;
    double za = a.pose.position.z;
    last_yaw_ = 0;

    // Set initial position at 0.2m behind the target
    target_state = Eigen::VectorXd::Zero(X_N);
    target_state << xa, 0, ya, 0, za, 0;

    ekf->setState(target_state);
}

}  // namespace armor_solver
