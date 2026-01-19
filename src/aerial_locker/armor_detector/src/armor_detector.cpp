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

#include "armor_detector/armor_detector.hpp"
// std
#include <algorithm>
#include <cmath>
#include <execution>
#include <vector>
// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/base.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
// project
#include <fmt/core.h>

#include "armor_detector/types.hpp"
#include "utils/common.hpp"

namespace armor_detector {
Detector::Detector(const int &bin_thres, const std::vector<utils::EnemyColor> &color,
                   const LightParams &l, const ArmorParams &a)
    : binary_thres(bin_thres), detect_color(color), light_params(l), armor_params(a) {}

std::vector<Armor> Detector::detect(const cv::Mat &input) noexcept {
    // 1. Preprocess the image
    binary_img = preprocessImage(input);
    // 2. Find lights
    lights_ = findLights(input, binary_img);
    // 3. Match lights to armors
    armors_ = matchLights(lights_);

    if (!armors_.empty() && corner_corrector != nullptr) {
        // Parallel processing
        std::for_each(std::execution::par, armors_.begin(), armors_.end(), [this](Armor &armor) {
            // 4. Correct the corners of the armor
            corner_corrector->correctCorners(armor, gray_img_);
        });
    }
    return armors_;
}
cv::Mat Detector::preprocessImage(const cv::Mat &rgb_img) noexcept {
    cv::cvtColor(rgb_img, gray_img_, cv::COLOR_RGB2GRAY);

    cv::Mat binary_img;
    cv::threshold(gray_img_, binary_img, binary_thres, 255, cv::THRESH_BINARY);

    return binary_img;
}

std::vector<Light> Detector::findLights(const cv::Mat &rgb_img,
                                        const cv::Mat &binary_img) noexcept {
    using std::vector;
    vector<vector<cv::Point>> contours;
    vector<cv::Vec4i> hierarchy;
    cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    vector<Light> lights;

    for (const auto &contour : contours) {
        if (contour.size() < 6) continue;

        auto light = Light(contour);

        if (isLight(light)) {
            int sum_r = 0, sum_b = 0;
            for (const auto &point : contour) {
                sum_r += rgb_img.at<cv::Vec3b>(point.y, point.x)[0];
                sum_b += rgb_img.at<cv::Vec3b>(point.y, point.x)[2];
            }
            if (std::abs(sum_r - sum_b) / static_cast<int>(contour.size()) >
                light_params.color_diff_thresh) {
                light.color = sum_r > sum_b ? utils::EnemyColor::RED : utils::EnemyColor::BLUE;
            }
            lights.emplace_back(light);
        }
    }
    std::sort(lights.begin(), lights.end(),
              [](const Light &l1, const Light &l2) { return l1.center.y < l2.center.y; });
    return lights;
}

bool Detector::isLight(const Light &light) noexcept {
    // The ratio of light (short side / long side)
    float ratio = light.width / light.length;
    bool ratio_ok = light_params.min_ratio < ratio && ratio < light_params.max_ratio;

    bool angle_ok = light.tilt_angle < light_params.max_angle;

    bool is_light = ratio_ok && angle_ok;

    return is_light;
}

std::vector<Armor> Detector::matchLights(const std::vector<Light> &lights) noexcept {
    std::vector<Armor> armors;
    // Loop all the pairing of lights
    for (auto light_1 = lights.begin(); light_1 != lights.end(); light_1++) {
        if (std::find(detect_color.begin(), detect_color.end(), light_1->color) ==
            detect_color.end())
            continue;
        double max_iter_width = light_1->length * armor_params.max_center_distance;

        for (auto light_2 = light_1 + 1; light_2 != lights.end(); light_2++) {
            if (light_2->center.y - light_1->center.y > max_iter_width) break;
            if (std::find(detect_color.begin(), detect_color.end(), light_2->color) ==
                detect_color.end())
                continue;
            if (containLight(light_1 - lights.begin(), light_2 - lights.begin(), lights)) {
                continue;
            }

            if (isArmor(*light_1, *light_2)) {
                armors.emplace_back(*light_1, *light_2);
            }
        }
    }

    return armors;
}

// Check if there is another light in the boundingRect formed by the 2 lights
bool Detector::containLight(const int i, const int j, const std::vector<Light> &lights) noexcept {
    const Light &light_1 = lights.at(i), light_2 = lights.at(j);
    auto points =
        std::vector<cv::Point2f>{light_1.left, light_1.right, light_2.left, light_2.right};
    auto bounding_rect = cv::boundingRect(points);
    double avg_length = (light_1.length + light_2.length) / 2.0;
    double avg_width = (light_1.width + light_2.width) / 2.0;
    // Only check lights in between
    for (int k = i + 1; k < j; k++) {
        const Light &test_light = lights.at(k);

        // 防止数字干扰
        if (test_light.width > 2 * avg_width) {
            continue;
        }
        // 防止红点准星或弹丸干扰
        if (test_light.length < 0.5 * avg_length) {
            continue;
        }

        if (bounding_rect.contains(test_light.left) || bounding_rect.contains(test_light.right) ||
            bounding_rect.contains(test_light.center)) {
            return true;
        }
    }
    return false;
}

bool Detector::isArmor(const Light &light_1, const Light &light_2) noexcept {
    // Ratio of the length of 2 lights (short side / long side)
    float light_length_ratio = light_1.length < light_2.length ? light_1.length / light_2.length
                                                               : light_2.length / light_1.length;
    bool light_ratio_ok = light_length_ratio > armor_params.min_light_ratio;

    // Distance between the center of 2 lights (unit : light length)
    float avg_light_length = (light_1.length + light_2.length) / 2;
    float center_distance = cv::norm(light_1.center - light_2.center) / avg_light_length;
    bool center_distance_ok = (armor_params.min_center_distance <= center_distance &&
                               center_distance < armor_params.max_center_distance);

    // Angle of light center connection and vertical line
    cv::Point2f diff = light_1.center - light_2.center;
    float angle = std::abs(std::atan(diff.x / diff.y)) / CV_PI * 180;
    bool angle_ok = angle < armor_params.max_angle;

    return light_ratio_ok && center_distance_ok && angle_ok;
}

void Detector::drawResults(cv::Mat &img) const noexcept {
    // Draw Lights

    for (const auto &light : lights_) {
        auto line_color = light.color == utils::EnemyColor::RED ? cv::Scalar(0, 255, 255)
                                                                : cv::Scalar(255, 255, 0);
        cv::line(img, light.left, light.right, line_color, 1);
    }

    // Draw armors
    for (const auto &armor : armors_) {
        // cv::line(img, armor.left_light.top, armor.right_light.bottom,
        // cv::Scalar(0, 255, 0), 1); cv::line(img, armor.left_light.bottom,
        // armor.right_light.top, cv::Scalar(0, 255, 0), 1);

        cv::line(img, armor.top_light.left, armor.top_light.right, cv::Scalar(0, 255, 0), 1,
                 cv::LINE_AA);
        cv::line(img, armor.bottom_light.left, armor.bottom_light.right, cv::Scalar(0, 255, 0), 1,
                 cv::LINE_AA);
        cv::line(img, armor.top_light.left, armor.bottom_light.left, cv::Scalar(0, 255, 0), 1,
                 cv::LINE_AA);
        cv::line(img, armor.top_light.right, armor.bottom_light.right, cv::Scalar(0, 255, 0), 1,
                 cv::LINE_AA);
    }
}

}  // namespace armor_detector
