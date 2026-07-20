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

#ifndef ARMOR_DETECTOR_ARMOR_POSE_ESTIMATOR_HPP_
#define ARMOR_DETECTOR_ARMOR_POSE_ESTIMATOR_HPP_

// std
#include <memory>
#include <vector>
// ros2
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
// project
#include "armor_detector/types.hpp"
#include "utils/math/pnp_solver.hpp"

namespace armor_detector {
class ArmorPoseEstimator {
   public:
    explicit ArmorPoseEstimator(sensor_msgs::msg::CameraInfo::SharedPtr camera_info);

    // Run PnP on armors and check reprojection error.
    // Returns true if reprojection error is acceptable.
    bool validate(const std::vector<Armor> &armors);

   private:
    std::unique_ptr<utils::PnPSolver> pnp_solver_;

    std::vector<cv::Point3f> all_object_points_;
    std::vector<cv::Point2f> image_points_;
    std::vector<cv::Point3f> object_points_;
};
}  // namespace armor_detector
#endif  // ARMOR_POSE_ESTIMATOR_HPP_
