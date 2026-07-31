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

#include "armor_solver/armor_solver_node.hpp"

// std
#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/exceptions.h>

#include <chrono>
#include <cmath>
#include <memory>
// project
#include "armor_solver/motion_model.hpp"

namespace armor_solver {
ArmorSolverNode::ArmorSolverNode(const rclcpp::NodeOptions &options)
    : Node("armor_solver", options), solver_(nullptr), tf_buffer_(this->get_clock()) {
    RCLCPP_INFO(this->get_logger(), "Starting ArmorSolverNode!");

    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    debug_mode_ = this->declare_parameter("debug", true);

    // Tracker
    tracking_thres_ = this->declare_parameter("tracker.tracking_thres", 5);
    lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);

    // Solver
    prediction_delay_ = this->declare_parameter("solver.prediction_delay", 0.0);
    tf_lookup_timeout_ = this->declare_parameter("solver.tf_lookup_timeout", 0.005);
    rate_limit_enabled_ = this->declare_parameter("solver.rate_limit_enabled", true);
    max_rate_ = this->declare_parameter("solver.max_rate", 400.0);
    error_gain_ = this->declare_parameter("solver.error_gain", 0.3);

    // EKF: state [yaw, v_yaw, pitch, v_pitch], measurement [yaw, pitch]
    auto f = Predict(0.005);
    auto h = Measure();

    // EKF parameters (stored as members for hot-reload)
    sigma2_q_ = this->declare_parameter("ekf.sigma2_q", 0.1);

    // Process noise (reads from member vars so ros2 param set takes effect)
    auto u_q = [this](const Eigen::VectorXd & /*x_p*/) {
        Eigen::Matrix<double, X_N, X_N> q = Eigen::Matrix<double, X_N, X_N>::Zero();
        double t = dt_;
        double q_y_y = pow(t, 4) / 4 * sigma2_q_, q_y_vy = pow(t, 3) / 2 * sigma2_q_,
               q_vy_vy = pow(t, 2) * sigma2_q_;
        // clang-format off
        q << q_y_y,   q_y_vy,  0,       0,
             q_y_vy,  q_vy_vy, 0,       0,
             0,       0,       q_y_y,   q_y_vy,
             0,       0,       q_y_vy,  q_vy_vy;
        // clang-format on
        return q;
    };

    // Measurement noise (reads from member vars)
    r_ = this->declare_parameter("ekf.r", 1e-4);
    auto u_r = [this](const Eigen::Matrix<double, Z_N, 1> & /*z*/) {
        Eigen::Matrix<double, Z_N, Z_N> r;
        // clang-format off
        r << r_, 0,
             0, r_;
        // clang-format on
        return r;
    };

    // Initial covariance
    Eigen::DiagonalMatrix<double, X_N> p0;
    p0.setIdentity();
    ekf_ = std::make_shared<RobotStateEKF>(f, h, u_q, u_r, p0);

    // Hot-reload parameter callback
    param_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&ArmorSolverNode::onSetParameters, this, std::placeholders::_1));

    // Subscriptions
    armor_sub_ = this->create_subscription<aerial_interfaces::msg::Armor>(
        "armor_detector/armor", rclcpp::SensorDataQoS(),
        std::bind(&ArmorSolverNode::armorCallback, this, std::placeholders::_1));

    // Publishers
    measure_pub_ =
        this->create_publisher<aerial_interfaces::msg::Measurement>("armor_solver/measurement", 1);
    target_pub_ = this->create_publisher<aerial_interfaces::msg::Target>("armor_solver/target", 1);
    gimbal_pub_ =
        this->create_publisher<aerial_interfaces::msg::GimbalCmd>("armor_solver/gimbal_cmd", 1);

    // Timer (4ms = 250Hz)
    pub_timer_ = this->create_wall_timer(std::chrono::milliseconds(4),
                                         std::bind(&ArmorSolverNode::timerCallback, this));
}

void ArmorSolverNode::armorCallback(const aerial_interfaces::msg::Armor::SharedPtr armor_ptr) {
    // Lazy initialize solver and tracker (weak_from_this not available in constructor)
    if (solver_ == nullptr) {
        solver_ = std::make_unique<Solver>(weak_from_this());
    }
    if (tracker_ == nullptr) {
        tracker_ = std::make_unique<Tracker>(weak_from_this());
        tracker_->tracking_thres = tracking_thres_;
        tracker_->maha_gate = this->declare_parameter("tracker.maha_gate", 50.0);
        tracker_->ekf = ekf_;
    }

    rclcpp::Time time = armor_ptr->header.stamp;

    // Publish measurement (debug)
    aerial_interfaces::msg::Measurement measure_msg;
    aerial_interfaces::msg::Target target_msg;
    target_msg.header.stamp = time;
    target_msg.header.frame_id = "odom";

    if (armor_ptr->valid) {
        geometry_msgs::msg::TransformStamped gimbal_tf;
        try {
            // Wait briefly for the next TF sample when image time is just ahead of
            // the current buffer, then interpolate between the surrounding samples.
            gimbal_tf = tf_buffer_.lookupTransform(
                "odom", "gimbal_link", time, rclcpp::Duration::from_seconds(tf_lookup_timeout_));
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "Dropping armor measurement: cannot get gimbal pose at "
                                 "image time: %s",
                                 ex.what());
            return;
        }

        const auto &rotation = gimbal_tf.transform.rotation;
        const tf2::Quaternion quaternion(rotation.x, rotation.y, rotation.z, rotation.w);
        double roll;
        double gimbal_pitch;
        double gimbal_yaw;
        tf2::Matrix3x3(quaternion).getRPY(roll, gimbal_pitch, gimbal_yaw);

        // Target absolute angle = gimbal angle at image time + angular deviation
        // from the optical axis. Keep the existing camera/EC sign conventions.
        double target_yaw = gimbal_yaw - armor_ptr->yaw;
        double target_pitch = gimbal_pitch + armor_ptr->pitch;

        if (tracker_->tracker_state == Tracker::LOST) {
            tracker_->init(target_yaw, target_pitch);
        } else {
            dt_ = (time - last_time_).seconds();
            tracker_->lost_thres = std::abs(static_cast<int>(lost_time_thres_ / dt_));
            tracker_->ekf->setPredictFunc(Predict(dt_));
            tracker_->update(target_yaw, target_pitch, true);
        }

        measure_msg.yaw = target_yaw;
        measure_msg.pitch = target_pitch;
    } else {
        // No valid detection
        if (tracker_->tracker_state != Tracker::LOST) {
            dt_ = (time - last_time_).seconds();
            tracker_->lost_thres = std::abs(static_cast<int>(lost_time_thres_ / dt_));
            tracker_->update(0.0, 0.0, false);
        }
    }

    measure_pub_->publish(measure_msg);

    // Fill and publish Target (always publish EKF state for debugging)
    const auto &s = tracker_->target_state;
    target_msg.yaw = s(0);
    target_msg.v_yaw = s(1);
    target_msg.pitch = s(2);
    target_msg.v_pitch = s(3);
    target_msg.tracking =
        (tracker_->tracker_state == Tracker::TRACKING ||
         tracker_->tracker_state == Tracker::TEMP_LOST);
    target_pub_->publish(target_msg);

    last_time_ = time;
    last_ekf_time_ = time;
    ekf_time_valid_ = true;
}

void ArmorSolverNode::timerCallback() {
    aerial_interfaces::msg::GimbalCmd control_msg;
    auto now = this->now();

    if (tracker_ && (tracker_->tracker_state == Tracker::TRACKING ||
                     tracker_->tracker_state == Tracker::TEMP_LOST)) {
        const auto &s = tracker_->target_state;
        double target_yaw = s(0);
        double target_pitch = s(2);

        // Forward-predict target angle using velocity estimate + prediction_delay
        // to compensate for image pipeline latency, serial delay, and mechanical lag
        if (ekf_time_valid_) {
            double dt = (now - last_ekf_time_).seconds();
            if (dt > 0.0 && dt < 0.5) {
                double pred_dt = dt + prediction_delay_;
                target_yaw += s(1) * pred_dt;    // yaw + v_yaw * (dt + delay)
                target_pitch += s(3) * pred_dt;  // pitch + v_pitch * (dt + delay)
            }
        }

        // Adaptive rate limiting: max step proportional to current error.
        // Large error → fast tracking; small error → automatic dampening.
        // Timer runs at 4ms (250Hz).
        if (rate_limit_enabled_) {
            constexpr double kDeg2Rad = M_PI / 180.0;
            constexpr double kInvFreq = 0.004;  // 250Hz timer period

            if (!tracking_first_frame_) {
                double ey = target_yaw - last_yaw_;
                double ep = target_pitch - last_pitch_;

                double max_dy = std::fabs(ey) * error_gain_;
                double max_dp = std::fabs(ep) * error_gain_;

                // Safety cap: never exceed absolute max rate
                double abs_max = max_rate_ * kDeg2Rad * kInvFreq;
                if (max_dy > abs_max) max_dy = abs_max;
                if (max_dp > abs_max) max_dp = abs_max;

                target_yaw = std::clamp(target_yaw, last_yaw_ - max_dy, last_yaw_ + max_dy);
                target_pitch = std::clamp(target_pitch, last_pitch_ - max_dp, last_pitch_ + max_dp);
            } else {
                tracking_first_frame_ = false;
            }
        }

        control_msg = solver_->solve(target_yaw, target_pitch, now);
        control_msg.tracking = true;
        control_msg.tentative = false;
        last_yaw_ = control_msg.yaw;
        last_pitch_ = control_msg.pitch;
    } else if (tracker_ && tracker_->tracker_state == Tracker::DETECTING) {
        control_msg.yaw = last_yaw_;
        control_msg.pitch = last_pitch_;
        control_msg.tracking = false;
        control_msg.tentative = true;
        tracking_first_frame_ = true;
    } else {
        control_msg.yaw = last_yaw_;
        control_msg.pitch = last_pitch_;
        control_msg.tracking = false;
        control_msg.tentative = false;
        tracking_first_frame_ = true;
    }

    gimbal_pub_->publish(control_msg);
}

rcl_interfaces::msg::SetParametersResult ArmorSolverNode::onSetParameters(
    const std::vector<rclcpp::Parameter> &parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : parameters) {
        if (param.get_name() == "ekf.sigma2_q") {
            sigma2_q_ = param.as_double();
            RCLCPP_INFO(get_logger(), "sigma2_q = %.4f", sigma2_q_);
        } else if (param.get_name() == "ekf.r") {
            r_ = param.as_double();
            RCLCPP_INFO(get_logger(), "r = %.4f", r_);
        } else if (param.get_name() == "tracker.tracking_thres") {
            tracking_thres_ = param.as_int();
            if (tracker_) tracker_->tracking_thres = tracking_thres_;
            RCLCPP_INFO(get_logger(), "tracking_thres = %d", static_cast<int>(tracking_thres_));
        } else if (param.get_name() == "tracker.maha_gate") {
            if (tracker_) tracker_->maha_gate = param.as_double();
            RCLCPP_INFO(get_logger(), "maha_gate = %.2f", param.as_double());
        } else if (param.get_name() == "tracker.lost_time_thres") {
            lost_time_thres_ = param.as_double();
            RCLCPP_INFO(get_logger(), "lost_time_thres = %.3f", lost_time_thres_);
        } else if (param.get_name() == "solver.prediction_delay") {
            prediction_delay_ = param.as_double();
            RCLCPP_INFO(get_logger(), "prediction_delay = %.4f", prediction_delay_);
        } else if (param.get_name() == "solver.max_rate") {
            max_rate_ = param.as_double();
            RCLCPP_INFO(get_logger(), "max_rate = %.1f deg/s", max_rate_);
        } else if (param.get_name() == "solver.error_gain") {
            error_gain_ = param.as_double();
            RCLCPP_INFO(get_logger(), "error_gain = %.2f", error_gain_);
        } else if (param.get_name() == "debug") {
            debug_mode_ = param.as_bool();
            RCLCPP_INFO(get_logger(), "debug = %s", debug_mode_ ? "true" : "false");
        }
    }
    return result;
}

}  // namespace armor_solver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(armor_solver::ArmorSolverNode)
