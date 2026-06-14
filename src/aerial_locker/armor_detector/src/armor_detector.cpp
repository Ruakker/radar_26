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
#include <array>
#include <cmath>
#include <execution>
#include <limits>
#include <rclcpp/logger.hpp>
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
      detect_colors(),
      light_params(l),
      armor_params(a) {}

std::vector<Armor> Detector::detect(const cv::Mat &input) noexcept {
    // 1. Preprocess the image
    binary_img = preprocessImage(input);
    // 2. Find lights
    lights_ = findLights(input, binary_img);
    // 3. Match lights to armors
    armors_ = matchLights(lights_);
    // 4. Filter inter-armor geometric inconsistency
    armors_ = filterInconsistentArmors(std::move(armors_));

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

bool Detector::extractAndValidateExtremalQuad(const std::vector<cv::Point> &contour,
                                              std::vector<cv::Point2f> &quad) const noexcept {
    if (contour.size() < 4) {
        return false;
    }

    // 使用极值点构造四边形：
    // top-left: min(x+y), top-right: max(x-y),
    // bottom-right: max(x+y), bottom-left: min(x-y)
    int idx_tl = -1;
    int idx_tr = -1;
    int idx_br = -1;
    int idx_bl = -1;
    float min_sum = std::numeric_limits<float>::infinity();
    float max_sum = -std::numeric_limits<float>::infinity();
    float min_diff = std::numeric_limits<float>::infinity();
    float max_diff = -std::numeric_limits<float>::infinity();
    for (size_t idx = 0; idx < contour.size(); ++idx) {
        const float x = static_cast<float>(contour[idx].x);
        const float y = static_cast<float>(contour[idx].y);
        const float sum = x + y;
        const float diff = x - y;
        if (sum < min_sum) {
            min_sum = sum;
            idx_tl = static_cast<int>(idx);
        }
        if (sum > max_sum) {
            max_sum = sum;
            idx_br = static_cast<int>(idx);
        }
        if (diff > max_diff) {
            max_diff = diff;
            idx_tr = static_cast<int>(idx);
        }
        if (diff < min_diff) {
            min_diff = diff;
            idx_bl = static_cast<int>(idx);
        }
    }

    if (idx_tl < 0 || idx_tr < 0 || idx_br < 0 || idx_bl < 0) {
        return false;
    }

    std::array<int, 4> corner_indices = {idx_tl, idx_tr, idx_br, idx_bl};
    std::sort(corner_indices.begin(), corner_indices.end());
    if (std::adjacent_find(corner_indices.begin(), corner_indices.end()) != corner_indices.end()) {
        return false;
    }

    quad.clear();
    quad.reserve(4);
    quad.emplace_back(static_cast<float>(contour[idx_tl].x), static_cast<float>(contour[idx_tl].y));
    quad.emplace_back(static_cast<float>(contour[idx_tr].x), static_cast<float>(contour[idx_tr].y));
    quad.emplace_back(static_cast<float>(contour[idx_br].x), static_cast<float>(contour[idx_br].y));
    quad.emplace_back(static_cast<float>(contour[idx_bl].x), static_cast<float>(contour[idx_bl].y));

    const double contour_area = std::fabs(cv::contourArea(contour));
    const double quad_area = std::fabs(cv::contourArea(quad));
    if (quad_area <= 1e-6) {
        return false;
    }

    const double coverage = contour_area / quad_area;
    if (coverage < light_params.min_quad_coverage || coverage > light_params.max_quad_coverage) {
        return false;
    }

    const auto edge_length = [](const cv::Point2f &p0, const cv::Point2f &p1) {
        return static_cast<double>(cv::norm(p0 - p1));
    };
    const auto edge_angle_deg = [](const cv::Point2f &p0, const cv::Point2f &p1) {
        const double dx = static_cast<double>(p1.x - p0.x);
        const double dy = static_cast<double>(p1.y - p0.y);
        return std::atan2(dy, dx) * 180.0 / CV_PI;
    };
    const auto parallel_angle_diff_deg = [](double a_deg, double b_deg) {
        double diff = std::fabs(a_deg - b_deg);
        while (diff >= 180.0) {
            diff -= 180.0;
        }
        if (diff > 90.0) {
            diff = 180.0 - diff;
        }
        return diff;
    };

    const double top_len = edge_length(quad[0], quad[1]);
    const double right_len = edge_length(quad[1], quad[2]);
    const double bottom_len = edge_length(quad[2], quad[3]);
    const double left_len = edge_length(quad[3], quad[0]);
    if (top_len <= 1e-3 || right_len <= 1e-3 || bottom_len <= 1e-3 || left_len <= 1e-3) {
        return false;
    }

    const double top_bottom_len_diff = std::abs(top_len - bottom_len) / std::max(top_len, bottom_len);
    const double left_right_len_diff = std::abs(left_len - right_len) / std::max(left_len, right_len);
    if (top_bottom_len_diff > light_params.max_opposite_length_ratio_diff ||
        left_right_len_diff > light_params.max_opposite_length_ratio_diff) {
        return false;
    }

    const double top_angle = edge_angle_deg(quad[0], quad[1]);
    const double bottom_angle = edge_angle_deg(quad[2], quad[3]);
    const double left_angle = edge_angle_deg(quad[3], quad[0]);
    const double right_angle = edge_angle_deg(quad[1], quad[2]);

    const double top_bottom_angle_diff = parallel_angle_diff_deg(top_angle, bottom_angle);
    const double left_right_angle_diff = parallel_angle_diff_deg(left_angle, right_angle);
    if (top_bottom_angle_diff > light_params.max_opposite_angle_diff_deg ||
        left_right_angle_diff > light_params.max_opposite_angle_diff_deg) {
        return false;
    }

    return true;
}

bool Detector::extractFitLineQuad(const std::vector<cv::Point> &contour,
                                  std::vector<cv::Point2f> &quad) const noexcept {
    if (contour.size() < 4) {
        // return false;
    }

    cv::RotatedRect rrect = cv::minAreaRect(contour);

    // Validate area
    float rect_area = rrect.size.width * rrect.size.height;
    if (rect_area < static_cast<float>(light_params.min_area) ||
        (light_params.max_area > 0.0F && rect_area > static_cast<float>(light_params.max_area))) {
        return false;
    }

    // Validate aspect ratio: short side / long side
    float short_side = std::min(rrect.size.width, rrect.size.height);
    float long_side = std::max(rrect.size.width, rrect.size.height);
    if (long_side <= 1e-3F) {
        return false;
    }
    float ratio = short_side / long_side;
    if (ratio < static_cast<float>(light_params.min_ratio) ||
        ratio > static_cast<float>(light_params.max_ratio)) {
        return false;
    }

    // Validate tilt angle
    float angle = rrect.angle;
    float short_angle = std::fabs(angle) > 45.0F ? 90.0F - std::fabs(angle) : std::fabs(angle);
    if (short_angle > static_cast<float>(light_params.max_angle)) {
        return false;
    }

    // Get the 4 corners of the rotated rectangle.
    // OpenCV returns them in bottom-right, top-right, top-left, bottom-left order.
    cv::Point2f corners[4];
    rrect.points(corners);

    // Reorder to top-left, top-right, bottom-right, bottom-left by sorting
    // by angle from centroid (same winding as the rest of the pipeline).
    cv::Point2f center = rrect.center;
    std::sort(corners, corners + 4, [&center](const cv::Point2f &a, const cv::Point2f &b) {
        return std::atan2(a.y - center.y, a.x - center.x) < std::atan2(b.y - center.y, b.x - center.x);
    });

    quad.clear();
    quad.assign(corners, corners + 4);

    // Validate coverage: contour area vs rect area
    const double contour_area = std::fabs(cv::contourArea(contour));
    const double quad_area = std::fabs(cv::contourArea(quad));
    if (quad_area <= 1e-6) {
        return false;
    }
    const double coverage = contour_area / quad_area;
    if (coverage < light_params.min_quad_coverage || coverage > light_params.max_quad_coverage) {
        return false;
    }

    return true;
}

std::vector<Light> Detector::findLights(const cv::Mat &rgb_img,
                                        const cv::Mat &binary_img) noexcept {
    using std::vector;
    vector<vector<cv::Point>> contours;
    vector<cv::Vec4i> hierarchy;
    // 使用 RETR_EXTERNAL 仅保留 ROI 中最外层轮廓。
    // 使用 CHAIN_APPROX_SIMPLE 减少冗余轮廓点，
    // 再通过 approxPolyDP 恢复四角点表示。
    cv::findContours(binary_img, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    vector<Light> lights;

    for (const auto &contour : contours) {
        // 面积过滤：在多边形拟合前剔除小噪声和大块粘连区域。
        const double contour_area = std::fabs(cv::contourArea(contour));
        if (contour_area < light_params.min_area) {
            continue;
        }
        if (light_params.max_area > 0.0 && contour_area > light_params.max_area) {
            continue;
        }

        vector<cv::Point2f> quad;
        if (!extractAndValidateExtremalQuad(contour, quad)) {
            continue;
        }

        auto light = Light(quad);

        if (isLight(light)) {
            // 沿四边形边缘采样并累加 R/B 值，估计灯条颜色。
            long long sum_r = 0;
            long long sum_b = 0;
            int sample_count = 0;
            for (size_t edge = 0; edge < quad.size(); ++edge) {
                cv::Point p0(static_cast<int>(std::lround(quad[edge].x)),
                             static_cast<int>(std::lround(quad[edge].y)));
                cv::Point p1(static_cast<int>(std::lround(quad[(edge + 1) % quad.size()].x)),
                             static_cast<int>(std::lround(quad[(edge + 1) % quad.size()].y)));
                if (!cv::clipLine(rgb_img.size(), p0, p1)) {
                    continue;
                }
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
                const double avg_intensity =
                    (sum_r + sum_b) / (2.0 * static_cast<double>(sample_count));
                if (avg_intensity >= static_cast<double>(light_params.purple_intensity_thresh)) {
                    light.color = utils::EnemyColor::PURPLE;
                    RCLCPP_INFO(rclcpp::get_logger("fuck"), "Detected purple light with avg intensity %.1f", avg_intensity);
                } else {
                    continue;
                }
            } else {
                light.color = sum_r > sum_b ? utils::EnemyColor::RED : utils::EnemyColor::BLUE;
                if (light.color == utils::EnemyColor::RED) {
                    RCLCPP_INFO(rclcpp::get_logger("fuck"), "Detected RED light");
                } else {
                    RCLCPP_INFO(rclcpp::get_logger("fuck"), "Detected BLUE light");
                }
                RCLCPP_INFO(rclcpp::get_logger("fuck"), "COLOR DIFF: %lf", avg_diff);
            }

            // 仅保留与 TRT 映射颜色一致的灯条。
            if (light.color != utils::EnemyColor::PURPLE &&
                std::find(detect_colors.begin(), detect_colors.end(), light.color) == detect_colors.end()) {
                continue;
            }

            lights.emplace_back(light);
        }
    }
    RCLCPP_INFO(rclcpp::get_logger("fuck"), "lights num: %zu", lights.size());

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

    // 灯条投影形状比例（横轴 / 纵轴）
    float ratio = fabs(light.left.x - light.right.x) / fabs(light.bottom.y - light.top.y);
    bool ratio_ok = light_params.min_ratio < ratio && ratio < light_params.max_ratio;

    // 图像中长边方向约束，用于抑制过度倾斜的误检。
    bool angle_ok = light.tilt_angle < light_params.max_angle;

    // 四边形转换后的二次面积约束。
    bool area_ok = light.area >= light_params.min_area &&
                   (light_params.max_area <= 0.0 || light.area <= light_params.max_area);

    bool is_light = ratio_ok && angle_ok && area_ok;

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

    // 用两灯条投影短轴（top-bottom）平均尺度归一化中心距，提升尺度鲁棒性。
    const float light_1_span = cv::norm(light_1.top - light_1.bottom);
    const float light_2_span = cv::norm(light_2.top - light_2.bottom);
    float avg_light_length = (light_1_span + light_2_span) * 0.5F;
    if (avg_light_length <= 1e-3F) {
        return false;
    }
    float center_distance = cv::norm(light_1.center - light_2.center) / avg_light_length;
    bool center_distance_ok = (armor_params.min_center_distance <= center_distance &&
                               center_distance < armor_params.max_center_distance);

    // 对于上下配对，中心连线应接近“两灯水平长轴的垂直方向”。
    // 先融合两灯水平轴，再取其法向，避免依赖图像全局竖直方向。
    cv::Point2f diff = light_1.center - light_2.center;
    const float diff_norm = cv::norm(diff);
    if (diff_norm <= 1e-3F) {
        return false;
    }

    cv::Point2f axis_1 = light_1.axis;
    cv::Point2f axis_2 = light_2.axis;
    if (axis_1.dot(axis_2) < 0.F) {
        axis_2 = -axis_2;
    }
    cv::Point2f avg_axis = axis_1 + axis_2;
    const float avg_axis_norm = cv::norm(avg_axis);
    if (avg_axis_norm <= 1e-3F) {
        return false;
    }
    avg_axis /= avg_axis_norm;

    const cv::Point2f axis_normal(-avg_axis.y, avg_axis.x);
    float cosine = std::abs(diff.dot(axis_normal)) / diff_norm;
    cosine = std::min(1.0F, std::max(0.0F, cosine));
    float angle = std::acos(cosine) / CV_PI * 180.F;
    bool angle_ok = angle < armor_params.max_angle;

    // 归一化横向偏移（沿两灯平均水平长轴方向），用于抑制跨面的错误配对。
    float horizontal_offset = std::abs(diff.dot(avg_axis)) / avg_light_length;
    bool offset_ok = horizontal_offset < armor_params.max_horizontal_offset;

    // 同一面的上下灯条，水平轴应近似平行。
    float axis_dot = std::abs(light_1.axis.dot(light_2.axis));
    axis_dot = std::min(1.0F, std::max(0.0F, axis_dot));
    float parallel_angle = std::acos(axis_dot) / CV_PI * 180.F;
    bool parallel_ok = parallel_angle < static_cast<float>(armor_params.max_parallel_angle_diff);

    // 同一面的灯条物理宽度相同，投影宽度也应接近。
    float min_w = std::min(light_1.width, light_2.width);
    float max_w = std::max(light_1.width, light_2.width);
    bool width_ok = (max_w > 1e-3F) && (min_w / max_w >= static_cast<float>(armor_params.min_width_ratio));

    return light_ratio_ok && center_distance_ok && angle_ok && offset_ok && parallel_ok && width_ok;
}

double Detector::pairCost(const Light &light_1, const Light &light_2) const noexcept {
    const double avg_length = std::max((light_1.length + light_2.length) * 0.5, 1e-6);
    const cv::Point2f diff = light_1.center - light_2.center;
    const double size_ratio =
        std::min(light_1.length, light_2.length) / std::max(light_1.length, light_2.length);

    cv::Point2f axis_1 = light_1.axis;
    cv::Point2f axis_2 = light_2.axis;
    if (axis_1.dot(axis_2) < 0.F) {
        axis_2 = -axis_2;
    }
    cv::Point2f avg_axis = axis_1 + axis_2;
    const double avg_axis_norm = cv::norm(avg_axis);
    double angle_to_axis_normal = 90.0;
    if (avg_axis_norm > 1e-6) {
        avg_axis /= static_cast<float>(avg_axis_norm);
        const cv::Point2f axis_normal(-avg_axis.y, avg_axis.x);
        const double diff_norm = cv::norm(diff);
        if (diff_norm > 1e-6) {
            double cosine = std::abs(diff.dot(axis_normal)) / diff_norm;
            cosine = std::clamp(cosine, 0.0, 1.0);
            angle_to_axis_normal = std::acos(cosine) / CV_PI * 180.0;
        }
    }

    double horizontal_offset = std::abs(diff.x) / avg_length;
    if (avg_axis_norm > 1e-6) {
        horizontal_offset = std::abs(diff.dot(avg_axis)) / avg_length;
    }

    // 平行度代价
    float axis_dot = std::abs(light_1.axis.dot(light_2.axis));
    axis_dot = std::min(1.0F, std::max(0.0F, axis_dot));
    double parallel_angle = std::acos(axis_dot) / CV_PI * 180.0;

    // 宽度比代价
    double min_w = std::min(light_1.width, light_2.width);
    double max_w = std::max(light_1.width, light_2.width);
    double width_ratio = (max_w > 1e-6) ? (min_w / max_w) : 0.0;

    // 代价越小越优：
    // 1) 尺寸越接近越好；
    // 2) 中心连线越接近两灯水平长轴法向越好；
    // 3) 沿两灯平均水平长轴方向的归一化偏移越小越好；
    // 4) 两灯水平轴越平行越好；
    // 5) 两灯宽度越接近越好。
    return (1.0 - size_ratio) +
           0.2 * (angle_to_axis_normal / std::max(armor_params.max_angle, 1.0)) +
           0.2 * (horizontal_offset / std::max(armor_params.max_horizontal_offset, 1e-3)) +
           0.2 * (parallel_angle / std::max(armor_params.max_parallel_angle_diff, 1.0)) +
           0.2 * (1.0 - width_ratio);
}

std::vector<Armor> Detector::filterInconsistentArmors(std::vector<Armor> armors) const noexcept {
    if (armors.size() < 2) {
        return armors;
    }

    auto avgLightWidth = [](const Armor &a) {
        return (a.top_light.width + a.bottom_light.width) * 0.5;
    };

    // Helper: fit a line through points using Total Least Squares (PCA).
    // Returns (centroid, direction). Direction is normalized.
    auto fitLineTLS = [](const std::vector<cv::Point2f> &pts)
        -> std::pair<cv::Point2f, cv::Point2f> {
        cv::Point2f centroid(0.F, 0.F);
        for (const auto &p : pts) {
            centroid += p;
               }
        centroid *= 1.0F / static_cast<float>(pts.size());

        float cov_xx = 0.F, cov_xy = 0.F, cov_yy = 0.F;
        for (const auto &p : pts) {
            float dx = p.x - centroid.x;
            float dy = p.y - centroid.y;
            cov_xx += dx * dx;
            cov_xy += dx * dy;
            cov_yy += dy * dy;
        }

        // Eigenvalue of 2x2 covariance for the principal direction
        float trace = cov_xx + cov_yy;
        float det = cov_xx * cov_yy - cov_xy * cov_xy;
        float disc = std::sqrt(std::max(0.F, trace * trace * 0.25F - det));
        float lambda = trace * 0.5F + disc;  // largest eigenvalue

        cv::Point2f dir(lambda - cov_yy, cov_xy);
        float dir_norm = cv::norm(dir);
        if (dir_norm > 1e-6F) {
            dir /= dir_norm;
        } else {
            dir = cv::Point2f(1.F, 0.F);
        }
        return {centroid, dir};
    };

    // Helper: perpendicular distance from point to line
    auto perpDist = [](const cv::Point2f &point, const cv::Point2f &line_centroid,
                       const cv::Point2f &line_dir) -> float {
        cv::Point2f d = point - line_centroid;
        return std::abs(d.x * (-line_dir.y) + d.y * line_dir.x);
    };

    // Helper: median of a vector of floats
    auto median = [](std::vector<float> v) -> float {
        if (v.empty()) return 0.F;
        std::sort(v.begin(), v.end());
        size_t n = v.size();
        return (n % 2 == 0) ? (v[n / 2 - 1] + v[n / 2]) * 0.5F : v[n / 2];
    };

    // Iterative collinearity filtering
    auto filterCollinearity = [&](std::vector<Armor> &ars) {
        constexpr int MAX_ITERS = 5;
        for (int iter = 0; iter < MAX_ITERS && ars.size() >= 3; ++iter) {
            std::vector<cv::Point2f> top_pts, bot_pts;
            top_pts.reserve(ars.size());
            bot_pts.reserve(ars.size());
            float avg_w = 0.F;
            for (const auto &a : ars) {
                top_pts.push_back(a.top_light.center);
                bot_pts.push_back(a.bottom_light.center);
                avg_w += static_cast<float>(avgLightWidth(a));
            }
            avg_w /= static_cast<float>(ars.size());
            float threshold = static_cast<float>(armor_params.max_collinear_dev) * avg_w;

            auto [top_centroid, top_dir] = fitLineTLS(top_pts);
            auto [bot_centroid, bot_dir] = fitLineTLS(bot_pts);

            // Find worst outlier
            int worst_idx = -1;
            float worst_dist = 0.F;
            for (size_t i = 0; i < ars.size(); ++i) {
                float d_top = perpDist(top_pts[i], top_centroid, top_dir);
                float d_bot = perpDist(bot_pts[i], bot_centroid, bot_dir);
                float d_max = std::max(d_top, d_bot);
                if (d_max > worst_dist) {
                    worst_dist = d_max;
                    worst_idx = static_cast<int>(i);
                }
            }

            if (worst_idx >= 0 && worst_dist > threshold) {
                ars.erase(ars.begin() + worst_idx);
            } else {
                break;
            }
        }
    };

    filterCollinearity(armors);
    if (armors.size() < 2) {
        return armors;
    }

    // Parallelism check
    {
        std::vector<cv::Point2f> top_pts, bot_pts;
        for (const auto &a : armors) {
            top_pts.push_back(a.top_light.center);
            bot_pts.push_back(a.bottom_light.center);
        }
        auto [_, top_dir] = fitLineTLS(top_pts);
        auto [__, bot_dir] = fitLineTLS(bot_pts);
        float dot = std::abs(top_dir.x * bot_dir.x + top_dir.y * bot_dir.y);
        dot = std::min(1.F, std::max(0.F, dot));
        float angle = std::acos(dot) / CV_PI * 180.F;
        if (angle > 15.F && armors.size() >= 3) {
            // Remove the armor with largest collinearity deviation
            auto [top_centroid, top_dir2] = fitLineTLS(top_pts);
            auto [bot_centroid, bot_dir2] = fitLineTLS(bot_pts);
            int worst_idx = -1;
            float worst_dist = 0.F;
            for (size_t i = 0; i < armors.size(); ++i) {
                float d = std::max(perpDist(top_pts[i], top_centroid, top_dir2),
                                   perpDist(bot_pts[i], bot_centroid, bot_dir2));
                if (d > worst_dist) {
                    worst_dist = d;
                    worst_idx = static_cast<int>(i);
                }
            }
            if (worst_idx >= 0) {
                armors.erase(armors.begin() + worst_idx);
            }
        }
    }

    // Vertical spacing consistency: v_ratio = center_distance / avg_light_width
    {
        std::vector<float> v_ratios;
        v_ratios.reserve(armors.size());
        for (const auto &a : armors) {
            float w = static_cast<float>(avgLightWidth(a));
            float dist = cv::norm(a.top_light.center - a.bottom_light.center);
            v_ratios.push_back(w > 1e-3F ? dist / w : 0.F);
        }
        float med = median(v_ratios);
        float thresh = static_cast<float>(armor_params.max_spacing_ratio_diff);
        for (size_t i = armors.size(); i > 0; --i) {
            if (std::abs(v_ratios[i - 1] - med) / std::max(med, 1e-3F) > thresh) {
                armors.erase(armors.begin() + static_cast<long>(i - 1));
                v_ratios.erase(v_ratios.begin() + static_cast<long>(i - 1));
            }
        }
    }

    if (armors.size() < 2) {
        return armors;
    }

    // Horizontal spacing consistency: adjacent armor center distance
    // Sort by x
    std::sort(armors.begin(), armors.end(),
              [](const Armor &a, const Armor &b) { return a.center.x < b.center.x; });

    bool changed = true;
    constexpr int MAX_SPACING_ITERS = 5;
    for (int iter = 0; iter < MAX_SPACING_ITERS && changed && armors.size() >= 3; ++iter) {
        changed = false;

        // Compute normalized adjacent distances
        std::vector<float> h_ratios(armors.size() - 1);
        for (size_t i = 0; i + 1 < armors.size(); ++i) {
            float avg_w = static_cast<float>((avgLightWidth(armors[i]) + avgLightWidth(armors[i + 1])) * 0.5);
            float dist = cv::norm(armors[i].center - armors[i + 1].center);
            h_ratios[i] = avg_w > 1e-3F ? dist / avg_w : 0.F;
        }
        float med = median(h_ratios);
        float thresh = static_cast<float>(armor_params.max_adjacent_ratio_diff);

        // Find worst pair
        int worst_pair = -1;
        float worst_dev = 0.F;
        for (size_t i = 0; i < h_ratios.size(); ++i) {
            float dev = std::abs(h_ratios[i] - med) / std::max(med, 1e-3F);
            if (dev > worst_dev) {
                worst_dev = dev;
                worst_pair = static_cast<int>(i);
            }
        }

        if (worst_pair >= 0 && worst_dev > thresh) {
            // Decide which armor in the pair to remove
            int idx_a = worst_pair;
            int idx_b = worst_pair + 1;

            // Score: collinearity deviation + v_ratio deviation + inverse area
            std::vector<cv::Point2f> top_pts, bot_pts;
            for (const auto &a : armors) {
                top_pts.push_back(a.top_light.center);
                bot_pts.push_back(a.bottom_light.center);
            }
            auto [top_centroid, top_dir] = fitLineTLS(top_pts);
            auto [bot_centroid, bot_dir] = fitLineTLS(bot_pts);

            std::vector<float> v_ratios;
            for (const auto &a : armors) {
                float w = static_cast<float>(avgLightWidth(a));
                float dist = cv::norm(a.top_light.center - a.bottom_light.center);
                v_ratios.push_back(w > 1e-3F ? dist / w : 0.F);
            }
            float v_med = median(v_ratios);

            auto score = [&](int idx) -> float {
                float d_col = std::max(perpDist(top_pts[idx], top_centroid, top_dir),
                                       perpDist(bot_pts[idx], bot_centroid, bot_dir));
                float d_v = std::abs(v_ratios[idx] - v_med) / std::max(v_med, 1e-3F);
                float inv_area = 1.F / static_cast<float>(std::max(armors[idx].lights_area, 1.0));
                return d_col + d_v * 50.F + inv_area * 100.F;
            };

            int remove_idx = score(idx_a) >= score(idx_b) ? idx_a : idx_b;
            armors.erase(armors.begin() + remove_idx);
            changed = true;
        }
    }

    // Final sort by x
    std::sort(armors.begin(), armors.end(),
              [](const Armor &a, const Armor &b) { return a.center.x < b.center.x; });

    return armors;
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
