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

#ifndef ARMOR_SOLVER_MOTION_MODEL_HPP_
#define ARMOR_SOLVER_MOTION_MODEL_HPP_

// std
#include <cmath>
// ceres
#include <ceres/ceres.h>
// project
#include "utils/math/extended_kalman_filter.hpp"

namespace armor_solver {

// State: [yaw, v_yaw, pitch, v_pitch]
// Measurement: [yaw, pitch]
constexpr int X_N = 4, Z_N = 2;

struct Predict {
    explicit Predict(double dt) : dt(dt) {}

    template <typename T>
    void operator()(const T x0[X_N], T x1[X_N]) {
        x1[0] = x0[0] + x0[1] * dt;  // yaw
        x1[1] = x0[1];                 // v_yaw (constant velocity)
        x1[2] = x0[2] + x0[3] * dt;  // pitch
        x1[3] = x0[3];                 // v_pitch (constant velocity)
    }

    double dt;
};

struct Measure {
    template <typename T>
    void operator()(const T x[X_N], T z[Z_N]) {
        z[0] = x[0];  // direct yaw observation
        z[1] = x[2];  // direct pitch observation
    }
};

using RobotStateEKF = utils::ExtendedKalmanFilter<X_N, Z_N, Predict, Measure>;

}  // namespace armor_solver
#endif
