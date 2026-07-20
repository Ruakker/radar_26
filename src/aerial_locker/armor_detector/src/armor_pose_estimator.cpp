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

namespace armor_detector {
ArmorPoseEstimator::ArmorPoseEstimator(sensor_msgs::msg::CameraInfo::SharedPtr camera_info) {
    pnp_solver_ = std::make_unique<utils::PnPSolver>(camera_info->k, camera_info->d);
    all_object_points_ =
        Armor::buildObjectPoints(LIGHT_WIDTH, LIGHT_HEIGHT, LIGHT_RADIAL, LIGHT_DISTANCE);
}

bool ArmorPoseEstimator::validate(const std::vector<Armor> &armors) {
    if (armors.size() < 2) {
        return false;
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
    if (!pnp_solver_->solvePnP(object_points_, image_points_, rvec, tvec)) {
        return false;
    }
    pnp_solver_->refinePnPLM(object_points_, image_points_, rvec, tvec);

    // Target must be in front of camera
    if (tvec.at<double>(2) < 0) {
        return false;
    }

    float reproj_error =
        pnp_solver_->calculateReprojectionError(object_points_, image_points_, rvec, tvec);
    return reproj_error <= 100.0F;
}

}  // namespace armor_detector
