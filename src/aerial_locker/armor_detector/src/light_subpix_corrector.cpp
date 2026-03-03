// Maintained by Chengfu Zou, GitHub Copilot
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

#include "armor_detector/light_subpix_corrector.hpp"

#include <algorithm>
#include <vector>

namespace armor_detector {

void LightSubpixCorrector::correctCorners(Armor &armor, const cv::Mat &gray_img) {
    if (gray_img.empty()) {
        return;
    }

    bool top_ok = refineLight(armor.top_light, gray_img);
    bool bottom_ok = refineLight(armor.bottom_light, gray_img);
    if (top_ok || bottom_ok) {
        armor.center = (armor.top_light.center + armor.bottom_light.center) * 0.5F;
    }
}

bool LightSubpixCorrector::refineLight(Light &light, const cv::Mat &gray_img) const {
    std::vector<cv::Point2f> corners(light.corners.begin(), light.corners.end());
    if (corners.size() != 4) {
        return false;
    }

    // 初始点必须位于图像内，否则会触发 cornerSubPix 断言。
    const cv::Rect image_rect(0, 0, gray_img.cols, gray_img.rows);
    for (const auto &point : corners) {
        if (!image_rect.contains(cv::Point(static_cast<int>(point.x), static_cast<int>(point.y)))) {
            return false;
        }
    }

    const int win = std::max(1, params_.win_size);
    const int zero = params_.zero_zone;
    const int max_iters = std::max(1, params_.max_iters);
    const double eps = std::max(1e-6, params_.epsilon);

    const cv::Size win_size(win, win);
    const cv::Size zero_zone(zero, zero);
    const cv::TermCriteria criteria(cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, max_iters,
                                    eps);

    try {
        cv::cornerSubPix(gray_img, corners, win_size, zero_zone, criteria);
    } catch (const cv::Exception &) {
        return false;
    }

    light.setFromQuad(corners);
    return true;
}

}  // namespace armor_detector
