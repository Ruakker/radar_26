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
#include <array>
#include <cmath>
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
constexpr double LIGHT_WIDTH = 0.012;
constexpr double LIGHT_HEIGHT = 0.008;
constexpr double LIGHT_RADIAL = 0.025;
constexpr double LIGHT_DISTANCE = 0.042;

// Struct used to store the light bar
struct Light {
    Light() = default;
    explicit Light(const std::vector<cv::Point2f> &quad) { setFromQuad(quad); }

    explicit Light(const std::vector<cv::Point> &quad) {
        std::vector<cv::Point2f> quad_f;
        quad_f.reserve(quad.size());
        for (const auto &p : quad) {
            quad_f.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
        }
        setFromQuad(quad_f);
    }

    void setFromQuad(const std::vector<cv::Point2f> &quad) {
        color = utils::EnemyColor::WHITE;
        if (quad.size() != 4) {
            RCLCPP_WARN(rclcpp::get_logger("armor_detector"), "Invalid quad in Light!");
            return;
        }

        cv::Point2f centroid(0.F, 0.F);
        for (const auto &point : quad) {
            centroid += point;
        }
        centroid *= 0.25F;

        std::array<cv::Point2f, 4> ordered;
        for (size_t i = 0; i < 4; ++i) {
            ordered[i] = quad[i];
        }
        std::sort(ordered.begin(), ordered.end(),
                  [&centroid](const cv::Point2f &a, const cv::Point2f &b) {
                      return std::atan2(a.y - centroid.y, a.x - centroid.x) <
                             std::atan2(b.y - centroid.y, b.x - centroid.x);
                  });
        corners = ordered;
        center = centroid;

        std::array<cv::Point2f, 4> by_x = corners;
        std::sort(by_x.begin(), by_x.end(),
                  [](const cv::Point2f &a, const cv::Point2f &b) { return a.x < b.x; });
        left = (by_x[0] + by_x[1]) * 0.5F;
        right = (by_x[2] + by_x[3]) * 0.5F;

        std::array<cv::Point2f, 4> by_y = corners;
        std::sort(by_y.begin(), by_y.end(), [](const cv::Point2f &a, const cv::Point2f &b) {
            if (std::abs(a.y - b.y) > 1e-3F) {
                return a.y < b.y;
            }
            return a.x < b.x;
        });
        if (by_y[0].x <= by_y[1].x) {
            top_left = by_y[0];
            top_right = by_y[1];
        } else {
            top_left = by_y[1];
            top_right = by_y[0];
        }
        if (by_y[2].x <= by_y[3].x) {
            bottom_left = by_y[2];
            bottom_right = by_y[3];
        } else {
            bottom_left = by_y[3];
            bottom_right = by_y[2];
        }
        top = (top_left + top_right) * 0.5F;
        bottom = (bottom_left + bottom_right) * 0.5F;

        std::array<float, 4> edge_length{};
        for (size_t i = 0; i < 4; ++i) {
            edge_length[i] = cv::norm(corners[i] - corners[(i + 1) % 4]);
        }
        length = *std::max_element(edge_length.begin(), edge_length.end());
        width = *std::min_element(edge_length.begin(), edge_length.end());

        axis = left - right;
        float axis_norm = cv::norm(axis);
        if (axis_norm > 1e-3F) {
            axis /= axis_norm;
        } else {
            axis = cv::Point2f(1.F, 0.F);
        }

        tilt_angle = std::atan2(std::abs(left.y - right.y), std::abs(left.x - right.x));
        tilt_angle = tilt_angle / CV_PI * 180.F;

        auto edge_angle = [this](int i, int j) {
            cv::Point2f e = corners[j] - corners[i];
            return std::atan2(e.y, e.x);
        };
        auto angle_diff = [](float a, float b) {
            float d = std::fabs(a - b);
            while (d > CV_PI) {
                d -= static_cast<float>(CV_PI);
            }
            return std::min(d, static_cast<float>(CV_PI) - d);
        };
        float d1 = angle_diff(edge_angle(0, 1), edge_angle(2, 3));
        float d2 = angle_diff(edge_angle(1, 2), edge_angle(3, 0));
        parallel_error = std::max(d1, d2) / CV_PI * 180.F;

        std::vector<cv::Point2f> polygon(corners.begin(), corners.end());
        area = std::fabs(cv::contourArea(polygon));
    }

    cv::Rect boundingRect() const {
        std::vector<cv::Point2f> polygon(corners.begin(), corners.end());
        return cv::boundingRect(polygon);
    }

    void translate(const cv::Point2f &offset) {
        center += offset;
        left += offset;
        right += offset;
        top_left += offset;
        top_right += offset;
        bottom_right += offset;
        bottom_left += offset;
        for (auto &corner : corners) {
            corner += offset;
        }
    }

    utils::EnemyColor color;
    std::array<cv::Point2f, 4> corners;
    cv::Point2f top_left, top_right, bottom_right, bottom_left;
    cv::Point2f left, right, top, bottom, center;
    cv::Point2f axis;
    double length, width;
    double area;
    float parallel_error;
    float tilt_angle;
};

// Struct used to store the armor
struct Armor {
    static constexpr const int N_LANDMARKS = 8;
    Armor() = default;
    Armor(const Light &l1, const Light &l2) {
        if (l1.center.y < l2.center.y) {
            top_light = l1, bottom_light = l2;
        } else {
            top_light = l2, bottom_light = l1;
        }

        center = (top_light.center + bottom_light.center) / 2;
        lights_area = top_light.area + bottom_light.area;
    }

    // 灯条宽、灯条高、灯条中心距离中轴距离、上下灯条中心的距离
    // 对于每个灯条，以左上、右上、右下、左下的顺序排列四个角点
    // 对于所有灯条对，以从左到右的顺序。对于每个灯条对，以从上到下的顺序
    // 坐标系定义（相机坐标系）：z 向前，x 向右，y 向下，原点位于几何中心
    static inline std::vector<cv::Point3f> buildObjectPoints(const double &light_w,
                                                             const double &light_h,
                                                             const double &radial,
                                                             const double &light_dis) noexcept {
        double half_light_w = light_w * 0.5;
        double half_light_h = light_h * 0.5;
        double half_light_dis = light_dis * 0.5;
        constexpr double kInvSqrt2 = 0.7071067811865476;
        double side_x = radial * kInvSqrt2;
        double side_z = -radial * kInvSqrt2;

        return {// 左相邻面-上灯条
                cv::Point3f(static_cast<float>(-side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis - half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(-side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis - half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(-side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis + half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(-side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis + half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),

                // 左相邻面-下灯条
                cv::Point3f(static_cast<float>(-side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis - half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(-side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis - half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(-side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis + half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(-side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis + half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),

                // 正对面-上灯条
                cv::Point3f(static_cast<float>(-half_light_w),
                            static_cast<float>(-half_light_dis - half_light_h),
                            static_cast<float>(-radial)),
                cv::Point3f(static_cast<float>(half_light_w),
                            static_cast<float>(-half_light_dis - half_light_h),
                            static_cast<float>(-radial)),
                cv::Point3f(static_cast<float>(half_light_w),
                            static_cast<float>(-half_light_dis + half_light_h),
                            static_cast<float>(-radial)),
                cv::Point3f(static_cast<float>(-half_light_w),
                            static_cast<float>(-half_light_dis + half_light_h),
                            static_cast<float>(-radial)),

                // 正对面-下灯条
                cv::Point3f(static_cast<float>(-half_light_w),
                            static_cast<float>(half_light_dis - half_light_h),
                            static_cast<float>(-radial)),
                cv::Point3f(static_cast<float>(half_light_w),
                            static_cast<float>(half_light_dis - half_light_h),
                            static_cast<float>(-radial)),
                cv::Point3f(static_cast<float>(half_light_w),
                            static_cast<float>(half_light_dis + half_light_h),
                            static_cast<float>(-radial)),
                cv::Point3f(static_cast<float>(-half_light_w),
                            static_cast<float>(half_light_dis + half_light_h),
                            static_cast<float>(-radial)),

                // 右相邻面-上灯条
                cv::Point3f(static_cast<float>(side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis - half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis - half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis + half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(-half_light_dis + half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),

                // 右相邻面-下灯条
                cv::Point3f(static_cast<float>(side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis - half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis - half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(side_x + kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis + half_light_h),
                            static_cast<float>(side_z - kInvSqrt2 * half_light_w)),
                cv::Point3f(static_cast<float>(side_x - kInvSqrt2 * half_light_w),
                            static_cast<float>(half_light_dis + half_light_h),
                            static_cast<float>(side_z + kInvSqrt2 * half_light_w))};
    }

    // Landmarks start from top left in clockwise order
    std::vector<cv::Point2f> landmarks() const {
        return {top_light.top_left,        top_light.top_right,     top_light.bottom_right,
                top_light.bottom_left,     bottom_light.top_left,   bottom_light.top_right,
                bottom_light.bottom_right, bottom_light.bottom_left};
    }

    // Light pairs part
    Light top_light, bottom_light;
    double lights_area;
    cv::Point2f center;
};

}  // namespace armor_detector
#endif  // ARMOR_DETECTOR_ARMOR_HPP_
