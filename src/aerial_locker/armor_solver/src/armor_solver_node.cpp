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

#include <iomanip>
#include <memory>
#include <sstream>
#include <vector>
// project
#include "armor_solver/motion_model.hpp"
#include "utils/common.hpp"

namespace armor_solver {
ArmorSolverNode::ArmorSolverNode(const rclcpp::NodeOptions &options)
    : Node("armor_solver", options), solver_(nullptr) {
    // Register logger
    RCLCPP_INFO(this->get_logger(), "Starting ArmorSolverNode!");

    debug_mode_ = this->declare_parameter("debug", true);

    // Tracker
    tracking_thres_ = this->declare_parameter("tracker.tracking_thres", 5);
    lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);
    min_position_diff_ = this->declare_parameter("tracker.min_position_diff", 1.0);

    // KF
    // state: x, v_x, y, v_y, z, v_z
    // measurement: yaw, pitch, distance
    // f - Process function
    auto f = Predict(0.005);
    // h - Observation function
    auto h = Measure();
    // update_Q - process noise covariance matrix
    double s2qxyz_ = this->declare_parameter("ekf.sigma2_q_xyz", 0.05);

    auto u_q = [this, s2qxyz_](const Eigen::VectorXd &x_p) {
        Eigen::Matrix<double, X_N, X_N> q = Eigen::Matrix<double, X_N, X_N>::Zero();
        double t = dt_;
        double q_x_x = pow(t, 4) / 4 * s2qxyz_, q_x_vx = pow(t, 3) / 2 * s2qxyz_,
               q_vx_vx = pow(t, 2) * s2qxyz_;
        double q_y_y = pow(t, 4) / 4 * s2qxyz_, q_y_vy = pow(t, 3) / 2 * s2qxyz_,
               q_vy_vy = pow(t, 2) * s2qxyz_;
        double q_z_z = pow(t, 4) / 4 * s2qxyz_, q_z_vz = pow(t, 3) / 2 * s2qxyz_,
               q_vz_vz = pow(t, 2) * s2qxyz_;
        // clang-format off
        //    x       v_x     y       v_y     z       v_z
        q <<  q_x_x,  q_x_vx, 0,      0,      0,      0,
              q_x_vx, q_vx_vx,0,      0,      0,      0,
              0,      0,      q_y_y,  q_y_vy, 0,      0,
              0,      0,      q_y_vy, q_vy_vy,0,      0,
              0,      0,      0,      0,      q_z_z,  q_z_vz,
              0,      0,      0,      0,      q_z_vz, q_vz_vz;
        // clang-format on
        return q;
    };
    // update_R - measurement noise covariance matrix
    double r_y_ = this->declare_parameter("ekf.r_y", 5e-6);
    double r_p_ = this->declare_parameter("ekf.r_p", 5e-6);
    double r_d_ = this->declare_parameter("ekf.r_d", 1e-5);
    auto u_r = [r_y_, r_p_, r_d_](const Eigen::Matrix<double, Z_N, 1> &z) {
        Eigen::Matrix<double, Z_N, Z_N> r;
        // double distance = z(2);
        // clang-format off
        r << r_y_, 0, 0,
             0, r_p_, 0,
             0, 0, r_d_;
        // clang-format on
        return r;
    };
    // P - error estimate covariance matrix
    Eigen::DiagonalMatrix<double, X_N> p0;
    p0.setIdentity();
    ekf_ = std::make_shared<RobotStateEKF>(f, h, u_q, u_r, p0);

    // Subscriber with tf2 message_filter
    // tf2 relevant
    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    // Create the timer interface before call to waitForTransform,
    // to avoid a tf2_ros::CreateTimerInterfaceException exception
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
        this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
    // subscriber and filter
    armor_sub_.subscribe(this, "armor_detector/armor", rmw_qos_profile_sensor_data);
    target_frame_ = this->declare_parameter("target_frame", "odom");
    gimbal_frame_ = this->declare_parameter("solver.gimbal_frame", "gimbal_link");
    gun_frame_ = this->declare_parameter("solver.gun_frame", "gun_link");
    tf2_filter_ = std::make_shared<tf2_filter>(
        armor_sub_, *tf2_buffer_, target_frame_, 10, this->get_node_logging_interface(),
        this->get_node_clock_interface(), std::chrono::duration<int>(1));
    // Register a callback with tf2_ros::MessageFilter to be called when
    // transforms are available
    tf2_filter_->registerCallback(&ArmorSolverNode::armorCallback, this);

    // Measurement publisher (for debug usage)
    measure_pub_ =
        this->create_publisher<aerial_interfaces::msg::Measurement>("armor_solver/measurement", 1);

    // Publisher
    target_pub_ = this->create_publisher<aerial_interfaces::msg::Target>("armor_solver/target", 1);
    gimbal_pub_ =
        this->create_publisher<aerial_interfaces::msg::GimbalCmd>("armor_solver/gimbal_cmd", 1);
    // Timer
    pub_timer_ = this->create_wall_timer(std::chrono::milliseconds(4),
                                         std::bind(&ArmorSolverNode::timerCallback, this));
    armor_target_.header.frame_id = "odom";

    if (debug_mode_) {
        initMarkers();
    }
}

void ArmorSolverNode::timerCallback() {
    if (solver_ == nullptr || tracker_ == nullptr) {
        return;
    }

    // Init message
    aerial_interfaces::msg::GimbalCmd control_msg;

    if (armor_target_.tracking) {
        try {
            if (!has_gimbal_to_gun_tf_ || debug_mode_) {
                const auto tf_gimbal_gun =
                    tf2_buffer_->lookupTransform(gimbal_frame_, gun_frame_, tf2::TimePointZero);
                tf2::fromMsg(tf_gimbal_gun.transform.rotation, q_gimbal_to_gun_);
                has_gimbal_to_gun_tf_ = true;
            }

            control_msg = solver_->solve(armor_target_, this->now(), q_gimbal_to_gun_);
            last_yaw_ = control_msg.yaw;
            last_pitch_ = control_msg.pitch;
            control_msg.tracking = true;
            control_msg.tentative = false;
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "TF lookup failed (%s <- %s): %s", gimbal_frame_.c_str(),
                                 gun_frame_.c_str(), ex.what());
            has_gimbal_to_gun_tf_ = false;
            control_msg.tracking = false;
            control_msg.tentative = false;
        } catch (...) {
            RCLCPP_ERROR(this->get_logger(), "Something went wrong in solver!");
            control_msg.tracking = false;
            control_msg.tentative = false;
        }
    } else {
        control_msg.yaw = last_yaw_;
        control_msg.pitch = last_pitch_;
        control_msg.tracking = false;
        if (tracker_->tracker_state == Tracker::DETECTING) {
            control_msg.tentative = true;
        } else {
            control_msg.tentative = false;
        }
    }

    if (debug_mode_) {
        publishMarkers(armor_target_, control_msg);
    }

    gimbal_pub_->publish(control_msg);
}

void ArmorSolverNode::initMarkers() noexcept {
    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    position_marker_.ns = "position";
    position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
    position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.005;
    position_marker_.color.a = 0.5;
    position_marker_.color.g = 1.0;
    linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
    linear_v_marker_.ns = "linear_v";
    linear_v_marker_.scale.x = 0.005;
    linear_v_marker_.scale.y = 0.01;
    linear_v_marker_.color.a = 0.5;
    linear_v_marker_.color.r = 1.0;
    linear_v_marker_.color.g = 1.0;
    trajectory_marker_.ns = "trajectory";
    trajectory_marker_.type = visualization_msgs::msg::Marker::ARROW;
    trajectory_marker_.scale.x = 0.001;
    trajectory_marker_.scale.y = 0.001;
    trajectory_marker_.scale.z = 0.001;
    trajectory_marker_.color.a = 0.5;
    trajectory_marker_.color.r = 1.0;
    trajectory_marker_.color.g = 0.0;
    trajectory_marker_.color.b = 0.0;

    marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("armor_solver/marker", 10);
}

void ArmorSolverNode::armorCallback(const aerial_interfaces::msg::Armor::SharedPtr armor_ptr) {
    // Lazy initialize solver and tracker owing to weak_from_this() can't be
    // called in constructor
    if (solver_ == nullptr) {
        solver_ = std::make_unique<Solver>(weak_from_this());
    }
    if (tracker_ == nullptr) {
        tracker_ = std::make_unique<Tracker>(weak_from_this());
        tracker_->tracking_thres = tracking_thres_;
        tracker_->ekf = ekf_;
        tracker_->min_position_diff = min_position_diff_;
    }

    // Create a new armor variable and transform it from camera frame to target frame.
    auto aimed_pos = std::make_shared<aerial_interfaces::msg::Armor>(*armor_ptr);

    // Tranform armor position from camera frame to world coordinate
    geometry_msgs::msg::PoseStamped ps;
    ps.header = aimed_pos->header;
    ps.pose = aimed_pos->pose;
    try {
        auto transformed_pose = tf2_buffer_->transform(ps, target_frame_);
        aimed_pos->header = transformed_pose.header;
        aimed_pos->pose = transformed_pose.pose;
    } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR(this->get_logger(), "Transform error: %s", ex.what());
        return;
    }

    // Project to the nearest point on the cylinder center cross-section circle
    // with respect to the gimbal frame origin.
    // Cylinder radius: 42 mm / 2 = 21 mm.
    constexpr double CYLINDER_RADIUS_M = 0.021;
    constexpr double EPS = 1e-6;
    try {
        const auto tf_target_from_gimbal =
            tf2_buffer_->lookupTransform(target_frame_, gimbal_frame_, tf2::TimePointZero);

        const tf2::Vector3 gimbal_origin_in_target(
            tf_target_from_gimbal.transform.translation.x,
            tf_target_from_gimbal.transform.translation.y,
            tf_target_from_gimbal.transform.translation.z);

        const tf2::Vector3 center(aimed_pos->pose.position.x, aimed_pos->pose.position.y,
                      aimed_pos->pose.position.z);

        tf2::Quaternion q;
        tf2::fromMsg(aimed_pos->pose.orientation, q);
        tf2::Matrix3x3 rot(q);
        tf2::Vector3 axis = rot * tf2::Vector3(0.0, 0.0, 1.0);
        if (axis.length2() <= EPS) {
            axis = tf2::Vector3(0.0, 0.0, 1.0);
        } else {
            axis.normalize();
        }

        const tf2::Vector3 u = gimbal_origin_in_target - center;
        tf2::Vector3 v = u - axis * u.dot(axis);

        if (v.length2() <= EPS) {
            tf2::Vector3 ref(1.0, 0.0, 0.0);
            if (std::abs(axis.dot(ref)) > 0.9) {
                ref = tf2::Vector3(0.0, 1.0, 0.0);
            }
            v = ref - axis * ref.dot(axis);
        }

        if (v.length2() > EPS) {
            v.normalize();
            const tf2::Vector3 nearest = center + v * CYLINDER_RADIUS_M;
            aimed_pos->pose.position.x = nearest.x();
            aimed_pos->pose.position.y = nearest.y();
            aimed_pos->pose.position.z = nearest.z();
        }
    } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Failed to get gimbal origin in %s: %s", target_frame_.c_str(),
                             ex.what());
    }

    // Init message
    aerial_interfaces::msg::Measurement measure_msg;
    aerial_interfaces::msg::Target target_msg;
    rclcpp::Time time = aimed_pos->header.stamp;
    target_msg.header.stamp = time;
    target_msg.header.frame_id = target_frame_;

    // Update tracker
    if (tracker_->tracker_state == Tracker::LOST) {
        tracker_->init(aimed_pos);
        target_msg.tracking = false;
    } else {
        dt_ = (time - last_time_).seconds();
        tracker_->lost_thres = std::abs(static_cast<int>(lost_time_thres_ / dt_));
        tracker_->ekf->setPredictFunc(Predict{dt_, MotionModel::CONSTANT_VELOCITY});
        tracker_->update(aimed_pos);
        // Publish measurement
        double y = tracker_->measurement(0);
        double p = tracker_->measurement(1);
        double d = tracker_->measurement(2);
        measure_msg.x = cos(y) * cos(p) * d;
        measure_msg.y = sin(y) * cos(p) * d;
        measure_msg.z = sin(p) * d;
        measure_pub_->publish(measure_msg);

        if (tracker_->tracker_state == Tracker::DETECTING) {
            target_msg.tracking = false;
        } else if (tracker_->tracker_state == Tracker::TRACKING ||
                   tracker_->tracker_state == Tracker::TEMP_LOST) {
            target_msg.tracking = true;
            // Fill target message
            const auto &state = tracker_->target_state;
            target_msg.position.x = state(0);
            target_msg.velocity.x = state(1);
            target_msg.position.y = state(2);
            target_msg.velocity.y = state(3);
            target_msg.position.z = state(4);
            target_msg.velocity.z = state(5);
        }
    }

    // Store and Publish the target_msg
    armor_target_ = target_msg;
    target_pub_->publish(target_msg);

    last_time_ = time;
}

void ArmorSolverNode::publishMarkers(const aerial_interfaces::msg::Target &target_msg,
                                     const aerial_interfaces::msg::GimbalCmd &gimbal_cmd) noexcept {
    position_marker_.header = target_msg.header;
    linear_v_marker_.header = target_msg.header;
    trajectory_marker_.header = target_msg.header;
    trajectory_marker_.header.frame_id = gun_frame_;

    visualization_msgs::msg::MarkerArray marker_array;

    if (target_msg.tracking) {
        double xc = target_msg.position.x, yc = target_msg.position.y, zc = target_msg.position.z;
        double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;
        position_marker_.action = visualization_msgs::msg::Marker::ADD;
        position_marker_.pose.position.x = xc;
        position_marker_.pose.position.y = yc;
        position_marker_.pose.position.z = zc;

        linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
        linear_v_marker_.points.clear();
        linear_v_marker_.points.emplace_back(position_marker_.pose.position);
        geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
        arrow_end.x += vx;
        arrow_end.y += vy;
        arrow_end.z += vz;
        linear_v_marker_.points.emplace_back(arrow_end);

        geometry_msgs::msg::Point start, end;
        start.x = start.y = start.z = 0;

        // Trajectory marker: always along gun_link +X (forward), length equals target distance.
        end.x = gimbal_cmd.distance;
        end.y = 0.0;
        end.z = 0.0;
        trajectory_marker_.action = visualization_msgs::msg::Marker::ADD;
        trajectory_marker_.points.clear();
        trajectory_marker_.points = {start, end};
    } else {
        geometry_msgs::msg::Point start, end;
        start.x = start.y = start.z = 0;

        // Trajectory marker: always along gun_link +X (forward), length equals target distance.
        end.x = 25.0;
        end.y = 0.0;
        end.z = 0.0;
        trajectory_marker_.action = visualization_msgs::msg::Marker::ADD;
        trajectory_marker_.points.clear();
        trajectory_marker_.points = {start, end};
        position_marker_.action = visualization_msgs::msg::Marker::DELETE;
        linear_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
    }

    marker_array.markers.emplace_back(position_marker_);
    marker_array.markers.emplace_back(trajectory_marker_);
    marker_array.markers.emplace_back(linear_v_marker_);
    marker_pub_->publish(marker_array);
}
}  // namespace armor_solver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(armor_solver::ArmorSolverNode)
