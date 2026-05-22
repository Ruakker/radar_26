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

#ifndef ARMOR_DETECTOR_DETECTOR_HPP_
#define ARMOR_DETECTOR_DETECTOR_HPP_

// std
#include <cmath>
#include <string>
#include <utils/common.hpp>
#include <vector>
// third party
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
// project
#include "armor_detector/light_subpix_corrector.hpp"
#include "armor_detector/types.hpp"

namespace armor_detector {
class Detector {
   public:
    struct LightParams {
        // short side / long side
        double min_ratio;
        double max_ratio;
        // light bar long edge angle to horizontal (deg)
        double max_angle;
        // contour area range
        double min_area;
        double max_area;
        // contour_area / quad_area range
        double min_quad_coverage;
        double max_quad_coverage;
        // max normalized opposite-edge length mismatch
        double max_opposite_length_ratio_diff;
        // max opposite-edge angle difference (deg)
        double max_opposite_angle_diff_deg;
        // polygon approximation epsilon ratio
        double poly_epsilon_ratio;
        // keep top-k candidates by area
        int max_lights;
        // color difference threshold (R/B average diff on quad edges)
        int color_diff_thresh;
        // minimum avg(R,B) to classify as purple when R/B diff is small
        int purple_intensity_thresh;
    };

    struct ArmorParams {
        // size similarity ratio between top and bottom lights
        double min_light_ratio;
        // normalized center distance range
        double min_center_distance;
        double max_center_distance;
        // angle to the normal of averaged light horizontal axes (deg)
        double max_angle;
        // normalized horizontal offset limit
        double max_horizontal_offset;
        // max angle between the two lights' horizontal axes (deg)
        double max_parallel_angle_diff;
        // min width ratio between the two lights (shorter/longer)
        double min_width_ratio;
        // collinearity deviation limit (× avg light width)
        double max_collinear_dev;
        // vertical spacing ratio deviation from median (relative)
        double max_spacing_ratio_diff;
        // adjacent armor center distance ratio deviation from median (relative)
        double max_adjacent_ratio_diff;
    };

    Detector(const int &bin_thres, const LightParams &l, const ArmorParams &a);

    std::vector<Armor> detect(const cv::Mat &input) noexcept;

    cv::Mat preprocessImage(const cv::Mat &input) noexcept;
    std::vector<Light> findLights(const cv::Mat &rbg_img, const cv::Mat &binary_img) noexcept;
    std::vector<Armor> matchLights(const std::vector<Light> &lights) noexcept;

    // For debug usage
    void drawResults(cv::Mat &img) const noexcept;

    // Parameters
    int binary_thres;
    std::vector<utils::EnemyColor> detect_colors;
    LightParams light_params;
    ArmorParams armor_params;

    std::unique_ptr<LightSubpixCorrector> subpix_corrector;

    // Debug msgs
    cv::Mat binary_img;

   private:
    bool extractAndValidateExtremalQuad(const std::vector<cv::Point> &contour,
                                        std::vector<cv::Point2f> &quad) const noexcept;
    bool extractFitLineQuad(const std::vector<cv::Point> &contour,
                            std::vector<cv::Point2f> &quad) const noexcept;
    bool isLight(const Light &possible_light) noexcept;
    bool isArmor(const Light &light_1, const Light &light_2) noexcept;
    double pairCost(const Light &light_1, const Light &light_2) const noexcept;
    std::vector<Armor> filterInconsistentArmors(std::vector<Armor> armors) const noexcept;

    cv::Mat gray_img_;

    std::vector<Light> lights_;
    std::vector<Armor> armors_;
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR_DETECTOR_HPP_
