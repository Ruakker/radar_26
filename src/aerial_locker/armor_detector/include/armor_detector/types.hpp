// Created by Chengfu Zou on 2023.10.26
// Maintained by Chengfu Zou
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

#ifndef ARMOR_DETECTOR_TYPES_HPP_
#define ARMOR_DETECTOR_TYPES_HPP_

// std
#include <algorithm>
#include <numeric>
#include <string>
// 3rd party
#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
// project
#include "utils/assert.hpp"
#include "utils/common.hpp"

namespace armor_detector {

// Armor size, Unit: m
constexpr double ARMOR_WIDTH = 50.0 / 1000.0;  // 55
constexpr double ARMOR_HEIGHT = 133.0 / 1000.0;  // 135

// Struct used to store the light bar
struct Light : public cv::RotatedRect {
    Light() = default;
    explicit Light(const std::vector<cv::Point> &contour)
        : cv::RotatedRect(cv::minAreaRect(contour)), color(utils::EnemyColor::WHITE) {
        if (contour.size() <= 0) {
            RCLCPP_WARN(rclcpp::get_logger("armor_detector"), "Empty contour in Light!");
            return;
        }

        center = std::accumulate(
            contour.begin(), contour.end(), cv::Point2f(0, 0),
            [n = static_cast<float>(contour.size())](const cv::Point2f &a, const cv::Point &b) {
                return a + cv::Point2f(b.x, b.y) / n;
            });

        cv::Point2f p[4];
        this->points(p);
        std::sort(p, p + 4, [](const cv::Point2f &a, const cv::Point2f &b) { return a.x < b.x; });
        left = (p[0] + p[1]) / 2;
        right = (p[2] + p[3]) / 2;

        length = cv::norm(left - right);
        width = cv::norm(p[0] - p[1]);

        axis = left - right;
        axis = axis / cv::norm(axis);

        // Calculate the tilt angle
        // The angle is the angle between the light bar and the horizontal line
        // 竖直方向灯条角度为 90, 水平方向灯条角度为 0
        tilt_angle = std::atan2(std::abs(left.y - right.y), std::abs(left.x - right.x));
        tilt_angle = tilt_angle / CV_PI * 180;
    }
    utils::EnemyColor color;
    cv::Point2f left, right, center;
    cv::Point2f axis;
    double length, width;
    float tilt_angle;
};

// Struct used to store the armor
struct Armor {
    static constexpr const int N_LANDMARKS = 6;
    Armor() = default;
    Armor(const Light &l1, const Light &l2) {
        if (l1.center.y < l2.center.y) {
            top_light = l1, bottom_light = l2;
        } else {
            top_light = l2, bottom_light = l1;
        }

        center = (top_light.center + bottom_light.center) / 2;
    }

    // Build the points in the object coordinate system, start from top left
    // in clockwise order
    template <typename PointType>
    static inline std::vector<PointType> buildObjectPoints(const double &w,
                                                           const double &h) noexcept {
        return {PointType(0, w / 2, h / 2), PointType(0, 0, h / 2),  PointType(0, -w / 2, h / 2),
                PointType(0, -w / 2, -h / 2), PointType(0, 0, -h / 2), PointType(0, w / 2, -h / 2)};
    }

    // Landmarks start from top left in clockwise order
    std::vector<cv::Point2f> landmarks() const {
        return {top_light.left,     top_light.center,    top_light.right,
                bottom_light.right, bottom_light.center, bottom_light.left};
    }

    // Light pairs part
    Light top_light, bottom_light;
    cv::Point2f center;
};

}  // namespace armor_detector
#endif  // ARMOR_DETECTOR_ARMOR_HPP_
