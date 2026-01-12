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

enum class MotionModel {
    CONSTANT_VELOCITY = 0,  // Constant velocity
    STATIONARY = 1,         // Stationary (no velocity)
};

// X_N: state dimension, Z_N: measurement dimension
constexpr int X_N = 6, Z_N = 3;

struct Predict {
    explicit Predict(double dt, MotionModel model = MotionModel::CONSTANT_VELOCITY)
        : dt(dt), model(model) {}

    template <typename T>
    void operator()(const T x0[X_N], T x1[X_N]) {
        for (int i = 0; i < X_N; i++) {
            x1[i] = x0[i];
        }

        // v_xyz
        if (model == MotionModel::CONSTANT_VELOCITY) {
            // linear velocity
            x1[0] += x0[1] * dt;
            x1[2] += x0[3] * dt;
            x1[4] += x0[5] * dt;
        } else {
            // no velocity
            x1[1] *= 0.;
            x1[3] *= 0.;
            x1[5] *= 0.;
        }
    }

    double dt;
    MotionModel model;
};

struct Measure {
    explicit Measure(double ref_yaw = 0.0) : ref_yaw_(ref_yaw) {}

    template <typename T>
    void operator()(const T x[X_N], T z[Z_N]) {
        // Armor position
        T x_a = x[0];
        T y_a = x[2];
        T z_a = x[4];

        // Calculate yaw with angle continuity
        T raw_yaw = ceres::atan2(y_a, x_a);
        z[0] = unwrapAngle(raw_yaw, T(ref_yaw_));
        setReferenceYaw(z[0].a);
        z[1] = ceres::atan2(z_a, ceres::sqrt(x_a * x_a + y_a * y_a));
        z[2] = ceres::sqrt(x_a * x_a + y_a * y_a + z_a * z_a);
    }

    void setReferenceYaw(double ref_yaw) { ref_yaw_ = ref_yaw; }

   private:
    template <typename T>
    static T unwrapAngle(const T& angle, const T& reference) {
        // Ceres-compatible implementation of angles::shortest_angular_distance
        T diff = angle - reference;
        T pi = T(M_PI);
        T two_pi = T(2.0 * M_PI);

        // Normalize to [-pi, pi] using the same logic as
        // angles::shortest_angular_distance but with ceres-compatible smooth
        // operations
        T result = diff;

        // Use smooth conditional operations for autodiff compatibility
        T n = ceres::floor((diff + pi) / two_pi);
        result = diff - n * two_pi;

        return reference + result;
    }

    double ref_yaw_;
};

using RobotStateEKF = utils::ExtendedKalmanFilter<X_N, Z_N, Predict, Measure>;

}  // namespace armor_solver
#endif
