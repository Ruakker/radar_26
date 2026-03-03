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

#ifndef ARMOR_DETECTOR_LIGHT_SUBPIX_CORRECTOR_HPP_
#define ARMOR_DETECTOR_LIGHT_SUBPIX_CORRECTOR_HPP_

#include <opencv2/opencv.hpp>

#include "armor_detector/types.hpp"

namespace armor_detector {

class LightSubpixCorrector {
   public:
    struct Params {
        int win_size;
        int zero_zone;
        int max_iters;
        double epsilon;
    };

    explicit LightSubpixCorrector(const Params &params) noexcept : params_(params) {}

    void correctCorners(Armor &armor, const cv::Mat &gray_img);

   private:
    bool refineLight(Light &light, const cv::Mat &gray_img) const;

    Params params_;
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR_LIGHT_SUBPIX_CORRECTOR_HPP_
