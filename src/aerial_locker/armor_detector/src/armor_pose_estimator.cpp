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

#include "armor_detector/types.hpp"
#include "utils/math/utils.hpp"

namespace armor_detector {
ArmorPoseEstimator::ArmorPoseEstimator(sensor_msgs::msg::CameraInfo::SharedPtr camera_info) {
    // Setup pnp solver
    pnp_solver_ = std::make_unique<utils::PnPSolver>(camera_info->k, camera_info->d);
    pnp_solver_->setObjectPoints(Armor::buildObjectPoints<cv::Point3f>(ARMOR_WIDTH, ARMOR_HEIGHT));

    // Store image dimensions from camera info
    image_width_ = camera_info->width;
    image_height_ = camera_info->height;

}

std::vector<aerial_interfaces::msg::Armor> ArmorPoseEstimator::extractArmorPoses(
    const std::vector<Armor> &armors, Eigen::Matrix3d R_imu_camera) {
    std::vector<aerial_interfaces::msg::Armor> armors_msg;

    for (const auto &armor : armors) {
        cv::Mat rvec, tvec;

        // Use PnP to get the initial pose information
        if (pnp_solver_->solvePnP(armor.landmarks(), rvec, tvec)) {
            pnp_solver_->refinePnPLM(armor.landmarks(), rvec, tvec);
            cv::Mat rmat;
            cv::Rodrigues(rvec, rmat);

            Eigen::Matrix3d R = utils::cvToEigen(rmat);
            Eigen::Vector3d t = utils::cvToEigen(tvec);

            Eigen::Quaterniond q(R);

            // Fill the armor message
            aerial_interfaces::msg::Armor armor_msg;

            // Fill x, y (normalized to [0, 1])
            armor_msg.x = armor.center.x / static_cast<float>(image_width_);
            armor_msg.y = armor.center.y / static_cast<float>(image_height_);

            // Fill pose
            armor_msg.pose.position.x = t(0);
            armor_msg.pose.position.y = t(1);
            armor_msg.pose.position.z = t(2);
            armor_msg.pose.orientation.x = q.x();
            armor_msg.pose.orientation.y = q.y();
            armor_msg.pose.orientation.z = q.z();
            armor_msg.pose.orientation.w = q.w();

            // Fill the distance to image center
            armor_msg.distance_to_image_center =
                pnp_solver_->calculateDistanceToCenter(armor.center);

            armors_msg.push_back(std::move(armor_msg));
        } else {
            RCLCPP_WARN(rclcpp::get_logger("armor_detector"), "PnP Failed!");
        }
    }

    return armors_msg;
}

}  // namespace armor_detector
