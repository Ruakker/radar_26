// Created by Chengfu Zou on 2024.1.19
// Copyright(C) FYT Vision Group. All rights resevred.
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

#ifndef RM_UTILS_PNP_SOLVER_HPP_
#define RM_UTILS_PNP_SOLVER_HPP_

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>
#include <unordered_map>
#include <vector>

namespace utils {
class PnPSolver {
   public:
    PnPSolver(const std::array<double, 9> &camera_matrix,
              const std::vector<double> &distortion_coefficients,
              cv::SolvePnPMethod method = cv::SOLVEPNP_ITERATIVE);

    // Get 3d position of the object coord system using PnP algorithm
    bool solvePnP(cv::InputArray object_points, cv::InputArray image_points, cv::Mat &rvec, cv::Mat &tvec) {
        return cv::solvePnP(object_points, image_points, camera_matrix_, distortion_coefficients_,
                            rvec, tvec, false, method_);
    }

    // Refine an existing PnP solution using Levenberg-Marquardt optimization
    bool refinePnPLM(cv::InputArray object_points, cv::InputArray image_points, cv::Mat &rvec, cv::Mat &tvec) {
        if (rvec.empty() || tvec.empty()) {
            return false;
        }
        cv::solvePnPRefineLM(object_points, image_points, camera_matrix_,
                             distortion_coefficients_, rvec, tvec);
        return true;
    }

    // Calculate the distance between armor center and image center
    float calculateDistanceToCenter(const cv::Point2f &image_point) const noexcept;

    double calculateReprojectionError(const std::vector<cv::Point3f> &object_points,
                                      const std::vector<cv::Point2f> &image_points,
                                      const cv::Mat &rvec, const cv::Mat &tvec) const noexcept;

   private:
    cv::Mat camera_matrix_;
    cv::Mat distortion_coefficients_;
    cv::SolvePnPMethod method_;
};
}  // namespace utils
#endif  // RM_UTILS_PNP_SOLVER_HPP_
