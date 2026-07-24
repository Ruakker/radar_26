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
#include <memory>
#include <string>
// ros2
#include <Eigen/src/Core/Matrix.h>

namespace armor_solver {
Tracker::Tracker(std::weak_ptr<rclcpp::Node> n)
    : tracker_state(LOST),
      measurement(Eigen::VectorXd::Zero(Z_N)),
      target_state(Eigen::VectorXd::Zero(X_N)),
      detect_count_(0),
      lost_count_(0),
      node_(n) {}

void Tracker::init(double yaw, double pitch) noexcept {
    target_state << yaw, 0.0, pitch, 0.0;
    ekf->setState(target_state);
    RCLCPP_INFO(rclcpp::get_logger("armor_tracker"), "Init EKF! yaw=%.3f pitch=%.3f", yaw, pitch);

    tracker_state = DETECTING;
}

void Tracker::update(double yaw, double pitch, bool matched) noexcept {
    // EKF predict
    Eigen::VectorXd ekf_prediction = ekf->predict();

    // Use EKF prediction as default target state
    target_state = ekf_prediction;

    if (matched) {
        measurement << yaw, pitch;

        // Mahalanobis gate: reject measurements too far from EKF prediction
        // Only apply when already tracking (DETECTING state has not converged yet)
        if (tracker_state == TRACKING || tracker_state == TEMP_LOST) {
            double maha = ekf->computeMahalanobisDistance(measurement);
            if (maha > maha_gate) {
                matched = false;
            }
        }

        if (matched) {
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

}  // namespace armor_solver
