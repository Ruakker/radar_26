// Copyright Chen Jun 2023. Licensed under the MIT License.
// Copyright xinyang 2021.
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

#ifndef RM_UTILS_LINEAR_KALMAN_FILTER_HPP_
#define RM_UTILS_LINEAR_KALMAN_FILTER_HPP_

// std
#include <functional>
// Eigen
#include <Eigen/Dense>

namespace utils {

// Linear Kalman Filter
// N_X: state vector dimension
// N_Z: measurement vector dimension
template <int N_X, int N_Z, class PredicFunc, class MeasureFunc>
class KalmanFilter {
   public:
    KalmanFilter() = default;

    using MatrixXX = Eigen::Matrix<double, N_X, N_X>;
    using MatrixZX = Eigen::Matrix<double, N_Z, N_X>;
    using MatrixXZ = Eigen::Matrix<double, N_X, N_Z>;
    using MatrixZZ = Eigen::Matrix<double, N_Z, N_Z>;
    using MatrixX1 = Eigen::Matrix<double, N_X, 1>;
    using MatrixZ1 = Eigen::Matrix<double, N_Z, 1>;

    using UpdateQFunc = std::function<MatrixXX(const Eigen::VectorXd &x_p)>;
    using UpdateRFunc = std::function<MatrixZZ(const MatrixZ1 &z)>;

    explicit KalmanFilter(const MatrixXX &f, const MatrixZX &h, const UpdateQFunc &u_q, const UpdateRFunc &u_r,
                          const MatrixXX &P0) noexcept
        : F(f), H(h), update_Q(u_q), update_R(u_r), P_post(P0) {
        Q = MatrixXX::Zero();
        R = MatrixZZ::Zero();
    }

    // Set the initial state
    void setState(const MatrixX1 &x0) noexcept { x_post = x0; }

    void setTransitionMatrix(const MatrixXX &f) noexcept { F = f; }

    void setObservationMatrix(const MatrixZX &h) noexcept { H = h; }

    // Compute a predicted state
    MatrixX1 predict() noexcept {
        x_pri = F * x_post;

        Q = update_Q(x_post);
        P_pri = F * P_post * F.transpose() + Q;
        x_post = x_pri;

        return x_pri;
    }

    // Update the estimated state based on measurement
    MatrixX1 update(const MatrixZ1 &z) noexcept {
        MatrixZ1 z_pri = H * x_pri;

        R = update_R(z);
        K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
        x_post = x_pri + K * (z - z_pri);
        P_post = (MatrixXX::Identity() - K * H) * P_pri;
        return x_post;
    }

   private:
    // State transition matrix
    MatrixXX F;
    // Observation matrix
    MatrixZX H;
    // Process noise covariance matrix
    UpdateQFunc update_Q;
    MatrixXX Q;
    // Measurement noise covariance matrix
    UpdateRFunc update_R;
    MatrixZZ R;

    // Priori error estimate covariance matrix
    MatrixXX P_pri;
    // Posteriori error estimate covariance matrix
    MatrixXX P_post;

    // Kalman gain
    MatrixXZ K;

    // Priori state
    MatrixX1 x_pri;
    // Posteriori state
    MatrixX1 x_post;
};

}  // namespace utils

#endif  // RM_UTILS_LINEAR_KALMAN_FILTER_HPP_
