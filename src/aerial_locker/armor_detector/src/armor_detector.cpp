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
#include <limits>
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
Detector::Detector(const int &bin_thres, const LightParams &l, const ArmorParams &a)
    : binary_thres(bin_thres),
      detect_color(utils::EnemyColor::WHITE),
      light_params(l),
      armor_params(a) {}

std::vector<Armor> Detector::detect(const cv::Mat &input) noexcept {
    // 1. Preprocess the image
    binary_img = preprocessImage(input);
    // 2. Find lights
    lights_ = findLights(input, binary_img);
    RCLCPP_INFO(rclcpp::get_logger("Detector"), "Found %zu light candidates", lights_.size());
    // 3. Match lights to armors
    armors_ = matchLights(lights_);

    if (!armors_.empty() && subpix_corrector != nullptr) {
        // Parallel processing
        std::for_each(std::execution::par, armors_.begin(), armors_.end(), [this](Armor &armor) {
            // 4. Correct the corners of the armor
            subpix_corrector->correctCorners(armor, gray_img_);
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
    (void)rgb_img;
    using std::vector;
    vector<vector<cv::Point>> contours;
    vector<cv::Vec4i> hierarchy;
    // 使用 RETR_EXTERNAL 仅保留 ROI 中最外层轮廓。
    // 使用 CHAIN_APPROX_SIMPLE 减少冗余轮廓点，
    // 再通过 approxPolyDP 恢复四角点表示。
    cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    vector<Light> lights;

    for (const auto &contour : contours) {
        // 合法的四边形候选至少需要 4 个轮廓点。
        if (contour.size() < 4) {
            continue;
        }

        // 面积过滤：在多边形拟合前剔除小噪声和大块粘连区域。
        const double contour_area = std::fabs(cv::contourArea(contour));
        if (contour_area < light_params.min_area) {
            continue;
        }
        if (light_params.max_area > 0.0 && contour_area > light_params.max_area) {
            continue;
        }

        // 轮廓拟合为多边形；epsilon 控制拟合强度。
        // 本流程仅保留凸四边形，用于建模矩形灯条的透视投影。
        const double perimeter = cv::arcLength(contour, true);
        vector<cv::Point> approx;
        cv::approxPolyDP(contour, approx, perimeter * light_params.poly_epsilon_ratio, true);
        if (approx.size() != 4 || !cv::isContourConvex(approx)) {
            continue;
        }

        auto light = Light(approx);

        if (isLight(light)) {
            // 沿四边形边缘采样并累加 R/B 值，估计灯条颜色。
            long long sum_r = 0;
            long long sum_b = 0;
            int sample_count = 0;
            for (size_t edge = 0; edge < approx.size(); ++edge) {
                const cv::Point &p0 = approx[edge];
                const cv::Point &p1 = approx[(edge + 1) % approx.size()];
                cv::LineIterator it(rgb_img, p0, p1, 8);
                for (int idx = 0; idx < it.count; ++idx, ++it) {
                    const auto &pix = rgb_img.at<cv::Vec3b>(it.pos());
                    sum_r += pix[0];
                    sum_b += pix[2];
                    ++sample_count;
                }
            }
            if (sample_count <= 0) {
                continue;
            }

            const double avg_diff = std::abs(sum_r - sum_b) / static_cast<double>(sample_count);
            if (avg_diff <= static_cast<double>(light_params.color_diff_thresh)) {
                continue;
            }

            light.color = sum_r > sum_b ? utils::EnemyColor::RED : utils::EnemyColor::BLUE;

            // 仅保留与 TRT 映射颜色一致的灯条。
            if (detect_color != light.color) {
                continue;
            }

            lights.emplace_back(light);
        }
    }

    // 仅保留面积前 K 的候选
    if (light_params.max_lights > 0 &&
        lights.size() > static_cast<size_t>(light_params.max_lights)) {
        auto keep_n = static_cast<size_t>(light_params.max_lights);
        std::nth_element(lights.begin(), lights.begin() + static_cast<long>(keep_n), lights.end(),
                         [](const Light &l1, const Light &l2) { return l1.area > l2.area; });
        lights.erase(lights.begin() + static_cast<long>(keep_n), lights.end());
    }

    std::sort(lights.begin(), lights.end(),
              [](const Light &l1, const Light &l2) { return l1.center.y < l2.center.y; });

    return lights;
}

bool Detector::isLight(const Light &light) noexcept {
    // 退化几何保护。
    if (light.length <= 1e-3) {
        return false;
    }

    // 灯条投影形状比例（短边 / 长边）。
    float ratio = light.width / light.length;
    bool ratio_ok = light_params.min_ratio < ratio && ratio < light_params.max_ratio;

    // 图像中长边方向约束，用于抑制过度倾斜的误检。
    bool angle_ok = light.tilt_angle < light_params.max_angle;

    // 四边形对边平行一致性。
    // parallel_error 越小，候选越接近矩形透视投影。
    bool parallel_ok = light.parallel_error < light_params.max_parallel_error;

    // 四边形转换后的二次面积约束。
    bool area_ok = light.area >= light_params.min_area &&
                   (light_params.max_area <= 0.0 || light.area <= light_params.max_area);

    bool is_light = ratio_ok && angle_ok && parallel_ok && area_ok;

    return is_light;
}

std::vector<Armor> Detector::matchLights(const std::vector<Light> &lights) noexcept {
    struct PairCandidate {
        int top_idx;
        int bottom_idx;
        double cost;
    };

    std::vector<PairCandidate> candidates;
    candidates.reserve(lights.size() * lights.size() / 2);

    // 枚举 ROI 内所有候选对。
    // 对当前目标，配对语义是“同一可见面上的上下灯条”。
    for (size_t i = 0; i < lights.size(); ++i) {
        for (size_t j = i + 1; j < lights.size(); ++j) {
            if (isArmor(lights[i], lights[j])) {
                // 按 y 坐标统一顺序为 (top, bottom)。
                int top_idx = lights[i].center.y < lights[j].center.y ? static_cast<int>(i)
                                                                      : static_cast<int>(j);
                int bottom_idx =
                    top_idx == static_cast<int>(i) ? static_cast<int>(j) : static_cast<int>(i);
                candidates.emplace_back(PairCandidate{
                    top_idx, bottom_idx, pairCost(lights[top_idx], lights[bottom_idx])});
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const PairCandidate &a, const PairCandidate &b) { return a.cost < b.cost; });

    std::vector<Armor> armors;
    std::vector<bool> used(lights.size(), false);
    // 从低代价到高代价做贪心一对一匹配。
    // 每个灯条最多使用一次，避免重复配对假设。
    for (const auto &candidate : candidates) {
        if (used[candidate.top_idx] || used[candidate.bottom_idx]) {
            continue;
        }
        used[candidate.top_idx] = true;
        used[candidate.bottom_idx] = true;
        armors.emplace_back(lights[candidate.top_idx], lights[candidate.bottom_idx]);
    }

    return armors;
}

bool Detector::isArmor(const Light &light_1, const Light &light_2) noexcept {
    const float len_max = static_cast<float>(std::max(light_1.length, light_2.length));
    if (len_max <= 1e-3F) {
        return false;
    }

    // 同一侧面的上下灯条，投影尺度应相近。
    float light_length_ratio =
        static_cast<float>(std::min(light_1.length, light_2.length) / len_max);
    bool light_ratio_ok = light_length_ratio >= armor_params.min_light_ratio;

    // 用平均灯条尺度归一化中心距，提升尺度鲁棒性。
    float avg_light_length = static_cast<float>((light_1.length + light_2.length) / 2.0);
    if (avg_light_length <= 1e-3F) {
        return false;
    }
    float center_distance = cv::norm(light_1.center - light_2.center) / avg_light_length;
    bool center_distance_ok = (armor_params.min_center_distance <= center_distance &&
                               center_distance < armor_params.max_center_distance);

    // 对于上下配对，中心连线应接近图像竖直方向。
    // 允许一定透视和中等 roll 带来的偏差。
    cv::Point2f diff = light_1.center - light_2.center;
    if (std::abs(diff.y) <= 1e-3F) {
        return false;
    }
    float angle = std::abs(std::atan(diff.x / diff.y)) / CV_PI * 180.F;
    bool angle_ok = angle < armor_params.max_angle;

    // 归一化横向偏移，用于抑制跨面的错误配对。
    float horizontal_offset = std::abs(diff.x) / avg_light_length;
    bool offset_ok = horizontal_offset < armor_params.max_horizontal_offset;

    return light_ratio_ok && center_distance_ok && angle_ok && offset_ok;
}

double Detector::pairCost(const Light &light_1, const Light &light_2) const noexcept {
    const double avg_length = std::max((light_1.length + light_2.length) * 0.5, 1e-6);
    const cv::Point2f diff = light_1.center - light_2.center;
    const double size_ratio =
        std::min(light_1.length, light_2.length) / std::max(light_1.length, light_2.length);
    const double angle_to_vertical = std::abs(std::atan2(diff.x, diff.y)) / CV_PI * 180.0;
    const double horizontal_offset = std::abs(diff.x) / avg_length;

    // 代价越小越优：
    // 1) 尺寸越接近越好；
    // 2) 中心连线越接近竖直越好；
    // 3) 归一化横向偏移越小越好。
    return (1.0 - size_ratio) + 0.6 * (angle_to_vertical / std::max(armor_params.max_angle, 1.0)) +
           0.4 * (horizontal_offset / std::max(armor_params.max_horizontal_offset, 1e-3));
}

void Detector::drawResults(cv::Mat &img) const noexcept {
    for (size_t idx = 0; idx < lights_.size(); ++idx) {
        const auto &light = lights_[idx];
        const auto line_color = light.color == utils::EnemyColor::RED ? cv::Scalar(0, 255, 255)
                                                                      : cv::Scalar(255, 255, 0);

        std::vector<cv::Point> polygon;
        polygon.reserve(4);
        for (const auto &corner : light.corners) {
            polygon.emplace_back(cv::Point(static_cast<int>(corner.x), static_cast<int>(corner.y)));
        }
        cv::polylines(img, polygon, true, line_color, 1, cv::LINE_AA);
        cv::line(img, light.left, light.right, line_color, 1, cv::LINE_AA);

        for (size_t corner_idx = 0; corner_idx < light.corners.size(); ++corner_idx) {
            const auto &corner = light.corners[corner_idx];
            const cv::Point corner_pt(static_cast<int>(corner.x), static_cast<int>(corner.y));
            cv::circle(img, corner_pt, 2, cv::Scalar(0, 255, 0), -1, cv::LINE_AA);
            cv::putText(img, std::to_string(corner_idx), corner_pt + cv::Point(2, -2),
                        cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 255, 0), 1, cv::LINE_AA);
        }

        const cv::Point center_pt(static_cast<int>(light.center.x),
                                  static_cast<int>(light.center.y));
        cv::circle(img, center_pt, 3, cv::Scalar(255, 0, 255), -1, cv::LINE_AA);
        cv::putText(img, "L" + std::to_string(idx), center_pt + cv::Point(4, -4),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(255, 0, 255), 1, cv::LINE_AA);
    }

    for (size_t pair_idx = 0; pair_idx < armors_.size(); ++pair_idx) {
        const auto &armor = armors_[pair_idx];
        const cv::Scalar pair_color(0, 255, 0);

        cv::line(img, armor.top_light.left, armor.top_light.right, pair_color, 1, cv::LINE_AA);
        cv::line(img, armor.bottom_light.left, armor.bottom_light.right, pair_color, 1,
                 cv::LINE_AA);
        cv::line(img, armor.top_light.left, armor.bottom_light.left, pair_color, 1, cv::LINE_AA);
        cv::line(img, armor.top_light.right, armor.bottom_light.right, pair_color, 1, cv::LINE_AA);

        cv::line(img, armor.top_light.center, armor.bottom_light.center, cv::Scalar(0, 165, 255), 1,
                 cv::LINE_AA);
        cv::circle(img, armor.top_light.center, 3, cv::Scalar(0, 165, 255), -1, cv::LINE_AA);
        cv::circle(img, armor.bottom_light.center, 3, cv::Scalar(0, 165, 255), -1, cv::LINE_AA);

        const cv::Point pair_text_pt(static_cast<int>(armor.center.x),
                                     static_cast<int>(armor.center.y));
        cv::putText(img, "P" + std::to_string(pair_idx), pair_text_pt + cv::Point(4, -4),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 165, 255), 1, cv::LINE_AA);
    }
}

}  // namespace armor_detector
