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

#include "armor_detector/armor_pose_estimator.hpp"

#include <algorithm>

#include "armor_detector/types.hpp"
#include "utils/math/utils.hpp"

namespace armor_detector {
ArmorPoseEstimator::ArmorPoseEstimator(sensor_msgs::msg::CameraInfo::SharedPtr camera_info) {
    // Setup pnp solver
    pnp_solver_ = std::make_unique<utils::PnPSolver>(camera_info->k, camera_info->d);
    all_object_points_ =
        Armor::buildObjectPoints(LIGHT_WIDTH, LIGHT_HEIGHT, LIGHT_RADIAL, LIGHT_DISTANCE);

    // Store image dimensions from camera info
    image_width_ = camera_info->width;
    image_height_ = camera_info->height;
}

aerial_interfaces::msg::Armor ArmorPoseEstimator::extractArmorPoses(
    const std::vector<Armor> &armors, Eigen::Matrix3d R_imu_camera) {
    aerial_interfaces::msg::Armor armor_msg;
    if (armors.empty()) {
        armor_msg.valid = false;
        return armor_msg;
    }

    image_points_.clear();
    for (const auto &armor : armors) {
        auto landmarks = armor.landmarks();
        image_points_.insert(image_points_.end(), landmarks.begin(), landmarks.end());
    }
    object_points_.clear();
    object_points_.reserve(armors.size() * Armor::N_LANDMARKS);
    object_points_.insert(object_points_.end(), all_object_points_.begin(),
                          all_object_points_.begin() + armors.size() * Armor::N_LANDMARKS);

    cv::Mat rvec, tvec;

    RCLCPP_WARN(rclcpp::get_logger("ArmorPoseEstimator"), "Extracting pose for %zu armors", armors.size());
    // print all image points
    for (size_t i = 0; i < image_points_.size(); ++i) {
        RCLCPP_INFO(rclcpp::get_logger("ArmorPoseEstimator"), "Image Point %zu: (%.2f, %.2f)", i, image_points_[i].x, image_points_[i].y);
    }

    // Use PnP to get the initial pose information
    if (pnp_solver_->solvePnP(object_points_, image_points_, rvec, tvec)) {
        pnp_solver_->refinePnPLM(object_points_, image_points_, rvec, tvec);
        cv::Mat rmat;
        cv::Rodrigues(rvec, rmat);

        Eigen::Matrix3d R = utils::cvToEigen(rmat);
        Eigen::Vector3d t = utils::cvToEigen(tvec);

        Eigen::Quaterniond q(R);

        // Fill pose
        armor_msg.pose.position.x = t(0);
        armor_msg.pose.position.y = t(1);
        armor_msg.pose.position.z = t(2);
        armor_msg.pose.orientation.x = q.x();
        armor_msg.pose.orientation.y = q.y();
        armor_msg.pose.orientation.z = q.z();
        armor_msg.pose.orientation.w = q.w();
        if (armor_msg.pose.position.z < 0) {
            RCLCPP_WARN(rclcpp::get_logger("ArmorPoseEstimator"), "Negative Z in PnP result");
            armor_msg.valid = false;
            return armor_msg;
        }

        float reproj_error = pnp_solver_->calculateReprojectionError(object_points_, image_points_, rvec, tvec);
        if (reproj_error > 100.0F) {
            RCLCPP_WARN(rclcpp::get_logger("armor_detector"), "High reprojection error: %.2f", reproj_error);
            armor_msg.valid = false;
            return armor_msg;
        }
        RCLCPP_INFO(rclcpp::get_logger("armor_detector"), "PnP reprojection error: %.2f", reproj_error);
        armor_msg.valid = true;
    } else {
        RCLCPP_WARN(rclcpp::get_logger("armor_detector"), "PnP Failed!");
        armor_msg.valid = false;
    }

    return armor_msg;
}

}  // namespace armor_detector
