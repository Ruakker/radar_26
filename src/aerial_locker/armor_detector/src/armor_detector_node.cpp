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
#include <iomanip>
#include <map>
#include <memory>
#include <numeric>
#include <sstream>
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
#include "armor_detector/armor_trt_detector.hpp"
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

    // TensorRT detector
    initTrtDetector();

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
    armor_marker_.type = visualization_msgs::msg::Marker::SPHERE;
    armor_marker_.scale.x = armor_marker_.scale.y = armor_marker_.scale.z = 0.02;
    armor_marker_.color.a = 0.5;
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

    tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
        this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_buffer_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
}

void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg) {
    auto img_rgb = cv_bridge::toCvShare(img_msg, "rgb8")->image;
    auto img_bgr = cv_bridge::toCvShare(img_msg, "bgr8")->image;

    std::vector<Armor> armors;
    if (trt_enable_ && trt_detector_ && trt_detector_->isInitialized()) {
        auto detections = trt_detector_->infer(img_bgr);
        cv::Mat debug_img;
        if (debug_) {
            debug_img = img_rgb.clone();
        }
        for (const auto &det : detections) {
            if (det.bbox.width <= 1.0F || det.bbox.height <= 1.0F) {
                continue;
            }

            int pad_x = static_cast<int>(det.bbox.width * trt_params_.roi_padding);
            int pad_y = static_cast<int>(det.bbox.height * trt_params_.roi_padding);

            int x = std::max(0, static_cast<int>(det.bbox.x) - pad_x);
            int y = std::max(0, static_cast<int>(det.bbox.y) - pad_y);
            int w = std::min(img_rgb.cols - x,
                             static_cast<int>(det.bbox.width) + pad_x * 2);
            int h = std::min(img_rgb.rows - y,
                             static_cast<int>(det.bbox.height) + pad_y * 2);
            if (w <= 1 || h <= 1) {
                continue;
            }
            cv::Rect roi(x, y, w, h);
            cv::Mat roi_img = img_rgb(roi);

            auto roi_armors = detectArmors(roi_img, img_msg->header, false, cv::Point2f(x, y));
            armors.insert(armors.end(), roi_armors.begin(), roi_armors.end());

            if (debug_) {
                cv::Mat roi_canvas = debug_img(roi);
                detector_->drawResults(roi_canvas);
            }
        }

        if (debug_) {
            for (const auto &det : detections) {
                cv::rectangle(debug_img, det.bbox, cv::Scalar(255, 165, 0), 2);
                std::ostringstream label;
                label << std::fixed << std::setprecision(2) << det.score;
                cv::putText(debug_img, label.str(),
                            cv::Point(static_cast<int>(det.bbox.x),
                                      std::max(0, static_cast<int>(det.bbox.y) - 5)),
                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 165, 0), 1);
            }
            auto final_time = this->now();
            auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;
            cv::circle(debug_img, cam_center_ - cam_img_offset_, 5, cv::Scalar(255, 0, 0), 2);
            std::stringstream latency_ss;
            latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
            auto latency_s = latency_ss.str();
            cv::putText(debug_img, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                        cv::Scalar(0, 255, 0), 2);
            result_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "rgb8", debug_img).toImageMsg());
            if (!detections.empty()) {
                binary_img_pub_.publish(
                    cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img)
                        .toImageMsg());
            }
        }
    } else {
        armors = detectArmors(img_rgb, img_msg->header, true);
    }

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
        .min_center_distance = declare_parameter("armor.min_center_distance", 0.8),
        .max_center_distance = declare_parameter("armor.max_center_distance", 3.2),
        .max_angle = declare_parameter("armor.max_angle", 35.0)};

    auto detector = std::make_unique<Detector>(binary_thres, detect_color, l_params, a_params);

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

void ArmorDetectorNode::initTrtDetector() {
    trt_enable_ = declare_parameter("trt.enable", true);
    trt_params_.engine_path =
        declare_parameter("trt.engine_path", std::string("package://armor_detector/model/armor.engine"));
    trt_params_.input_width = declare_parameter("trt.input_width", 640);
    trt_params_.input_height = declare_parameter("trt.input_height", 640);
    trt_params_.num_classes = declare_parameter("trt.num_classes", 3);
    trt_params_.conf_thres = declare_parameter("trt.conf_thres", 0.25);
    trt_params_.iou_thres = declare_parameter("trt.iou_thres", 0.45);
    trt_params_.max_det = declare_parameter("trt.max_det", 100);
    trt_params_.input_rgb = declare_parameter("trt.input_rgb", true);
    trt_params_.letterbox = declare_parameter("trt.letterbox", true);
    trt_params_.bbox_format = declare_parameter("trt.bbox_format", std::string("xywh"));
    trt_params_.output_normalized = declare_parameter("trt.output_normalized", false);
    trt_params_.roi_padding = declare_parameter("trt.roi_padding", 0.1);

    trt_params_.engine_path = utils::URLResolver::getResolvedPath(trt_params_.engine_path);
    if (!trt_enable_) {
        return;
    }

    trt_detector_ = std::make_unique<ArmorTrtDetector>(trt_params_, this->get_logger());
    if (!trt_detector_->isInitialized()) {
        RCLCPP_WARN(this->get_logger(), "TensorRT detector init failed, fallback to original detector");
        trt_enable_ = false;
        trt_detector_.reset();
    }
}

std::vector<Armor> ArmorDetectorNode::detectArmors(const cv::Mat &img,
                                                   const std_msgs::msg::Header &header,
                                                   bool publish_debug,
                                                   const cv::Point2f &offset) {
    auto armors = detector_->detect(img);

    if (offset.x != 0.0F || offset.y != 0.0F) {
        for (auto &armor : armors) {
            auto apply_offset = [&](Light &light) {
                light.cv::RotatedRect::center += offset;
                light.center += offset;
                light.left += offset;
                light.right += offset;
            };
            apply_offset(armor.top_light);
            apply_offset(armor.bottom_light);
            armor.center = (armor.top_light.center + armor.bottom_light.center) / 2.0F;
        }
    }

    if (publish_debug && debug_) {
        auto final_time = this->now();
        auto latency = (final_time - header.stamp).seconds() * 1000;

        binary_img_pub_.publish(
            cv_bridge::CvImage(header, "mono8", detector_->binary_img).toImageMsg());

        auto debug_img = img.clone();
        detector_->drawResults(debug_img);

        cv::circle(debug_img, cam_center_ - cam_img_offset_, 5, cv::Scalar(255, 0, 0), 2);
        std::stringstream latency_ss;
        latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
        auto latency_s = latency_ss.str();
        cv::putText(debug_img, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                    cv::Scalar(0, 255, 0), 2);
        result_img_pub_.publish(
            cv_bridge::CvImage(header, "rgb8", debug_img).toImageMsg());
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
        } else if (param.get_name() == "armor.min_center_distance") {
            detector_->armor_params.min_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_center_distance") {
            detector_->armor_params.max_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_angle") {
            detector_->armor_params.max_angle = param.as_double();
        }
    }
    return result;
}

void ArmorDetectorNode::createDebugPublishers() noexcept {
    this->declare_parameter("armor_detector.result_img.jpeg_quality", 50);
    this->declare_parameter("armor_detector.binary_img.jpeg_quality", 50);
    binary_img_pub_ = image_transport::create_publisher(this, "armor_detector/binary_img");
    result_img_pub_ = image_transport::create_publisher(this, "armor_detector/result_img");
}

void ArmorDetectorNode::destroyDebugPublishers() noexcept {
    binary_img_pub_.shutdown();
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
