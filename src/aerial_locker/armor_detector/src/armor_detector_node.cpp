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

// std
#include <algorithm>
#include <cstddef>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <numeric>
#include <string>
#include <vector>
// ros2
#include <cv_bridge/cv_bridge.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>

#include <image_transport/image_transport.hpp>
#include <rclcpp/qos.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
// third party
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
// project
#include "armor_detector/armor_detector_node.hpp"
#include "armor_detector/types.hpp"
#include "utils/assert.hpp"
#include "utils/common.hpp"
#include "utils/math/pnp_solver.hpp"
#include "utils/math/utils.hpp"
#include "utils/url_resolver.hpp"

namespace armor_detector {
ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions &options)
    : Node("armor_detector", options) {
    RCLCPP_INFO(this->get_logger(), "Starting ArmorDetectorNode!");
    // Detector
    detector_ = initDetector();

    // Armors Publisher
    armors_pub_ = this->create_publisher<aerial_interfaces::msg::Armors>("armor_detector/armors",
                                                                     rclcpp::SensorDataQoS());

    // Transform initialize
    odom_frame_ = this->declare_parameter("target_frame", "odom");
    imu_to_camera_ = Eigen::Matrix3d::Identity();

    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    armor_marker_.ns = "armors";
    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
    armor_marker_.scale.x = 0.03;
    armor_marker_.scale.y = 0.15;
    armor_marker_.scale.z = 0.12;
    armor_marker_.color.a = 1.0;
    armor_marker_.color.r = 1.0;
    armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

    text_marker_.ns = "classification";
    text_marker_.action = visualization_msgs::msg::Marker::ADD;
    text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_marker_.scale.z = 0.1;
    text_marker_.color.a = 1.0;
    text_marker_.color.r = 1.0;
    text_marker_.color.g = 1.0;
    text_marker_.color.b = 1.0;
    text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

    marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("armor_detector/marker", 10);

    // Debug Publishers
    debug_ = this->declare_parameter("debug", true);
    if (debug_) {
        createDebugPublishers();
    }
    // Debug param change moniter
    debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    debug_cb_handle_ =
        debug_param_sub_->add_parameter_callback("debug", [this](const rclcpp::Parameter &p) {
            debug_ = p.as_bool();
            debug_ ? createDebugPublishers() : destroyDebugPublishers();
        });

    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "camera_info", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::SharedPtr camera_info) {
            cam_center_ = cv::Point2f(camera_info->k[2], camera_info->k[5]);
            cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(*camera_info);
            // Setup armor pose solver
            armor_pose_estimator_ = std::make_unique<ArmorPoseEstimator>(cam_info_);
            cam_info_sub_.reset();
        });

    img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "image_raw", rclcpp::SensorDataQoS(),
        std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));

    // target_sub_ = this->create_subscription<aerial_interfaces::msg::Target>(
    //   "armor_solver/target",
    //   rclcpp::SensorDataQoS(),
    //   std::bind(&ArmorDetectorNode::targetCallback, this,
    //   std::placeholders::_1));

    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
        this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
}

void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg) {
    // Detect armors
    auto armors = detectArmors(img_msg);

    if (cam_info_ == nullptr) {
        RCLCPP_ERROR(this->get_logger(),
                  "Camera info is not available, cannot compensate armor corners.");
        return;
    }

    // Init message
    armors_msg_.header = img_msg->header;
    armors_msg_.armors.clear();

    // Extract armor poses
    if (armor_pose_estimator_ != nullptr) {
        armors_msg_.armors = armor_pose_estimator_->extractArmorPoses(armors, imu_to_camera_);
    } else {
        RCLCPP_WARN(this->get_logger(), "PnP Failed!");
    }

    // Publishing marker
    if (debug_) {
        marker_array_.markers.clear();
        armor_marker_.id = 0;
        text_marker_.id = 0;
        armor_marker_.header = text_marker_.header = armors_msg_.header;
        // Fill the markers
        for (const auto &armor : armors_msg_.armors) {
            armor_marker_.pose = armor.pose;
            armor_marker_.id++;
            text_marker_.pose.position = armor.pose.position;
            text_marker_.id++;
            text_marker_.pose.position.y -= 0.1;
            text_marker_.text = armor.number;
            marker_array_.markers.emplace_back(armor_marker_);
            marker_array_.markers.emplace_back(text_marker_);
        }
        publishMarkers();
    }

    // Publishing detected armors
    armors_pub_->publish(armors_msg_);
}

std::unique_ptr<Detector> ArmorDetectorNode::initDetector() {
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].step = 1;
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = 255;
    int binary_thres = declare_parameter("binary_thres", 160, param_desc);
    std::vector<std::string> detect_color_str =
        declare_parameter("detect_color", std::vector<std::string>{"RED", "BLUE"});
    std::vector<utils::EnemyColor> detect_color;
    for (const auto &color_str : detect_color_str) {
        if (color_str == "RED") {
            detect_color.push_back(utils::EnemyColor::RED);
        } else if (color_str == "BLUE") {
            detect_color.push_back(utils::EnemyColor::BLUE);
        } else {
            RCLCPP_ERROR(this->get_logger(), "Unknown color: %s", color_str.c_str());
        }
    }

    Detector::LightParams l_params = {
        .min_ratio = declare_parameter("light.min_ratio", 0.08),
        .max_ratio = declare_parameter("light.max_ratio", 0.4),
        .max_angle = declare_parameter("light.max_angle", 40.0),
        .color_diff_thresh = static_cast<int>(declare_parameter("light.color_diff_thresh", 25))};

    Detector::ArmorParams a_params = {
        .min_light_ratio = declare_parameter("armor.min_light_ratio", 0.6),
        .min_small_center_distance = declare_parameter("armor.min_small_center_distance", 0.8),
        .max_small_center_distance = declare_parameter("armor.max_small_center_distance", 3.2),
        .min_large_center_distance = declare_parameter("armor.min_large_center_distance", 3.2),
        .max_large_center_distance = declare_parameter("armor.max_large_center_distance", 5.0),
        .max_angle = declare_parameter("armor.max_angle", 35.0)};

    auto detector = std::make_unique<Detector>(binary_thres, detect_color, l_params, a_params);

    // Init classifier
    namespace fs = std::filesystem;
    fs::path model_path =
        utils::URLResolver::getResolvedPath("package://armor_detector/model/lenet.onnx");
    fs::path label_path =
        utils::URLResolver::getResolvedPath("package://armor_detector/model/label.txt");
    FYT_ASSERT_MSG(fs::exists(model_path) && fs::exists(label_path),
                   model_path.string() + " Not Found!");

    double threshold = this->declare_parameter("classifier_threshold", 0.7);
    std::vector<std::string> ignore_classes =
        this->declare_parameter("ignore_classes", std::vector<std::string>{"negative"});
    detector->classifier =
        std::make_unique<NumberClassifier>(model_path, label_path, threshold, ignore_classes);

    // Init Corrector
    bool use_pca = this->declare_parameter("use_pca", true);
    if (use_pca) {
        detector->corner_corrector = std::make_unique<LightCornerCorrector>();
    }

    // Set dynamic parameter callback
    on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&ArmorDetectorNode::onSetParameters, this, std::placeholders::_1));

    return detector;
}

std::vector<Armor> ArmorDetectorNode::detectArmors(
    const sensor_msgs::msg::Image::ConstSharedPtr &img_msg) {
    // Convert ROS img to cv::Mat
    auto img = cv_bridge::toCvShare(img_msg, "rgb8")->image;

    auto armors = detector_->detect(img);

    auto final_time = this->now();
    auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;

    // Publish debug info
    if (debug_) {
        binary_img_pub_.publish(
            cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img).toImageMsg());

        if (!armors.empty()) {
            auto all_num_img = detector_->getAllNumbersImage();
            number_img_pub_.publish(
                *cv_bridge::CvImage(img_msg->header, "mono8", all_num_img).toImageMsg());
        }

        detector_->drawResults(img);

        // Draw camera center on image
        cv::circle(img, cam_center_ - cam_img_offset_, 5, cv::Scalar(255, 0, 0), 2);
        // Draw latency
        std::stringstream latency_ss;
        latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
        auto latency_s = latency_ss.str();
        cv::putText(img, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                    cv::Scalar(0, 255, 0), 2);
        result_img_pub_.publish(cv_bridge::CvImage(img_msg->header, "rgb8", img).toImageMsg());
    }

    return armors;
}

rcl_interfaces::msg::SetParametersResult ArmorDetectorNode::onSetParameters(
    std::vector<rclcpp::Parameter> parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : parameters) {
        if (param.get_name() == "binary_thres") {
            detector_->binary_thres = param.as_int();
        } else if (param.get_name() == "classifier_threshold") {
            detector_->classifier->threshold = param.as_double();
        } else if (param.get_name() == "light.min_ratio") {
            detector_->light_params.min_ratio = param.as_double();
        } else if (param.get_name() == "light.max_ratio") {
            detector_->light_params.max_ratio = param.as_double();
        } else if (param.get_name() == "light.max_angle") {
            detector_->light_params.max_angle = param.as_double();
        } else if (param.get_name() == "light.color_diff_thresh") {
            detector_->light_params.color_diff_thresh = param.as_int();
        } else if (param.get_name() == "armor.min_light_ratio") {
            detector_->armor_params.min_light_ratio = param.as_double();
        } else if (param.get_name() == "armor.min_small_center_distance") {
            detector_->armor_params.min_small_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_small_center_distance") {
            detector_->armor_params.max_small_center_distance = param.as_double();
        } else if (param.get_name() == "armor.min_large_center_distance") {
            detector_->armor_params.min_large_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_large_center_distance") {
            detector_->armor_params.max_large_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_angle") {
            detector_->armor_params.max_angle = param.as_double();
        }
    }
    return result;
}

// void ArmorDetectorNode::targetCallback(const
// aerial_interfaces::msg::Target::SharedPtr target_msg) {
//   if (target_msg->tracking) {
//     tracked_target_ = target_msg;
//   } else {
//     tracked_target_ = nullptr;
//     if (!tracked_armors_.empty()) {
//       tracked_armors_.clear();
//     }
//   }
// }

void ArmorDetectorNode::createDebugPublishers() noexcept {
    this->declare_parameter("armor_detector.result_img.jpeg_quality", 50);
    this->declare_parameter("armor_detector.binary_img.jpeg_quality", 50);
    binary_img_pub_ = image_transport::create_publisher(this, "armor_detector/binary_img");
    number_img_pub_ = image_transport::create_publisher(this, "armor_detector/number_img");
    result_img_pub_ = image_transport::create_publisher(this, "armor_detector/result_img");
}

void ArmorDetectorNode::destroyDebugPublishers() noexcept {
    binary_img_pub_.shutdown();
    number_img_pub_.shutdown();
    result_img_pub_.shutdown();
}

void ArmorDetectorNode::publishMarkers() noexcept {
    using Marker = visualization_msgs::msg::Marker;
    armor_marker_.action = armors_msg_.armors.empty() ? Marker::DELETEALL : Marker::ADD;
    marker_array_.markers.emplace_back(armor_marker_);
    marker_pub_->publish(marker_array_);
}

}  // namespace armor_detector

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(armor_detector::ArmorDetectorNode)
