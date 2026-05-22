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
#include <stdexcept>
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
#include "armor_detector/light_subpix_corrector.hpp"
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

    // Detection mode
    use_trt_ = this->declare_parameter("use_trt", false);

    // TensorRT detector (only init when use_trt is true)
    if (use_trt_) {
        initTrtDetector();
    } else {
        RCLCPP_INFO(this->get_logger(), "TRT disabled, using traditional detector on full image.");
    }

    // Armors Publisher
    armor_pub_ = this->create_publisher<aerial_interfaces::msg::Armor>("armor_detector/armor",
                                                                       rclcpp::SensorDataQoS());

    // Transform initialize
    odom_frame_ = this->declare_parameter("target_frame", "odom");
    imu_to_camera_ = Eigen::Matrix3d::Identity();

    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    armor_marker_.ns = "armor";
    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.type = visualization_msgs::msg::Marker::CYLINDER;
    armor_marker_.scale.x = armor_marker_.scale.y = 0.042;
    armor_marker_.scale.z = 0.020;
    armor_marker_.color.a = 0.5;
    armor_marker_.color.b = 1.0;
    armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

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

    // Color
    std::vector<std::string> detect_color_str =
        declare_parameter("detect_color", std::vector<std::string>{"RED", "BLUE"});
    for (const auto &color_str : detect_color_str) {
        if (color_str == "RED") {
            detect_colors.push_back(utils::EnemyColor::RED);
        } else if (color_str == "BLUE") {
            detect_colors.push_back(utils::EnemyColor::BLUE);
        } else if (color_str == "PURPLE") {
            detect_colors.push_back(utils::EnemyColor::PURPLE);
        } else {
            RCLCPP_ERROR(this->get_logger(), "Unknown color: %s", color_str.c_str());
        }
    }

    // Set traditional detector colors from detect_colors (non-TRT mode)
    if (!use_trt_ && !detect_colors.empty()) {
        detector_->detect_colors = detect_colors;
    }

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
    std::vector<TrtDetection> detections;
    cv::Mat debug_img;
    if (debug_) {
        debug_img = img_rgb.clone();
    }

    if (use_trt_) {
        // TRT mode: use TRT detector for ROI pre-detection
        detections = trt_detector_->infer(img_bgr);

        std::sort(detections.begin(), detections.end(),
                  [](const TrtDetection &a, const TrtDetection &b) { return a.score > b.score; });
        for (const auto &det : detections) {
            if (det.bbox.width <= 1.0F || det.bbox.height <= 1.0F) {
                continue;
            }
            utils::EnemyColor mapped_color = utils::EnemyColor::PURPLE;
            if (!mapTrtClassToColor(det.class_id, mapped_color)) {
                continue;
            }
            if (std::find(detect_colors.begin(), detect_colors.end(), mapped_color) ==
                detect_colors.end()) {
                continue;
            }

            // Expand the ROI by a certain ratio to avoid cutting off the armor
            int pad_x = static_cast<int>(det.bbox.width * trt_params_.roi_padding);
            int pad_y = static_cast<int>(det.bbox.height * trt_params_.roi_padding);

            int x = std::max(0, static_cast<int>(det.bbox.x) - pad_x);
            int y = std::max(0, static_cast<int>(det.bbox.y) - pad_y);
            int w = std::min(img_rgb.cols - x, static_cast<int>(det.bbox.width) + pad_x * 2);
            int h = std::min(img_rgb.rows - y, static_cast<int>(det.bbox.height) + pad_y * 2);
            if (w <= 1 || h <= 1) {
                continue;
            }
            cv::Rect roi(x, y, w, h);
            cv::Mat roi_img = img_rgb(roi);

            detector_->detect_colors = {mapped_color};
            armors = detectArmors(roi_img, img_msg->header, cv::Point2f(x, y));

            if (debug_) {
                cv::Mat roi_canvas = debug_img(roi);
                detector_->drawResults(roi_canvas);
            }
            break;  // Only process the highest confidence detection
        }
    } else {
        // Traditional mode: run detector directly on full image
        armors = detectArmors(img_rgb, img_msg->header);

        if (debug_) {
            detector_->drawResults(debug_img);
        }
    }

    if (debug_) {
        // Draw TRT detection boxes (only meaningful in TRT mode)
        for (const auto &det : detections) {
            utils::EnemyColor mapped_color = utils::EnemyColor::PURPLE;
            mapTrtClassToColor(det.class_id, mapped_color);

            cv::Scalar box_color(255, 255, 255);
            if (mapped_color == utils::EnemyColor::BLUE) {
                box_color = cv::Scalar(80, 120, 255);
            } else if (mapped_color == utils::EnemyColor::RED) {
                box_color = cv::Scalar(255, 80, 80);
            }

            cv::rectangle(debug_img, det.bbox, box_color, 2);
            std::ostringstream label;
            label << std::fixed << std::setprecision(2) << det.score;
            cv::putText(debug_img, label.str(),
                        cv::Point(static_cast<int>(det.bbox.x),
                                  std::max(0, static_cast<int>(det.bbox.y) - 5)),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1);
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
        binary_img_pub_.publish(
            cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img).toImageMsg());
    }

    if (cam_info_ == nullptr) {
        RCLCPP_ERROR(this->get_logger(),
                     "Camera info is not available, cannot compensate armor corners.");
        return;
    }

    // Extract armor poses
    armor_msg_.valid = false;
    if (armor_pose_estimator_ != nullptr) {
        // 按照灯条面积取前 2 armors
        if (armors.size() > 2) {
            std::nth_element(
                armors.begin(), armors.begin() + 2, armors.end(),
                [](const Armor &a1, const Armor &a2) { return a1.lights_area > a2.lights_area; });
            armors.erase(armors.begin() + 2, armors.end());
        }
        std::sort(armors.begin(), armors.end(),
                  [](const Armor &a1, const Armor &a2) { return a1.center.x < a2.center.x; });
        armor_msg_ = armor_pose_estimator_->extractArmorPoses(armors, imu_to_camera_);
        armor_msg_.header = img_msg->header;
        if (armor_msg_.valid == false) {
            // RCLCPP_WARN(this->get_logger(), "Failed to extract armor pose.");
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "PnP Failed!");
    }

    // Publishing marker
    if (debug_) {
        marker_array_.markers.clear();
        armor_marker_.id = 0;
        armor_marker_.header = armor_msg_.header;
        // Fill the markers
        armor_marker_.pose.position = armor_msg_.pose.position;
        // PnP 解算得到的姿态以 Z 轴为前方（相机坐标系），但 CYLINDER 类型的 Marker 以 Y 轴为前方，需要进行坐标轴变换
        tf2::Quaternion q_from_pnp;
        tf2::fromMsg(armor_msg_.pose.orientation, q_from_pnp);

        // 创建一个将 Z 轴旋转到 Y 轴的修正量 (绕 X 轴旋转 90 度)
        tf2::Quaternion q_adj;
        q_adj.setRPY(M_PI / 2.0, 0, 0);

        // 合并旋转：先修正 Marker 轴向，再应用 PnP 姿态
        tf2::Quaternion q_final = q_from_pnp * q_adj;
        armor_marker_.pose.orientation = tf2::toMsg(q_final.normalize());
        armor_marker_.id++;
        marker_array_.markers.emplace_back(armor_marker_);
        publishMarkers();
    }

    // Publishing detected armor
    armor_pub_->publish(armor_msg_);
}

std::unique_ptr<Detector> ArmorDetectorNode::initDetector() {
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].step = 1;
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = 255;
    int binary_thres = declare_parameter("binary_thres", 160, param_desc);

    Detector::LightParams l_params = {
        .min_ratio = declare_parameter("light.min_ratio", 0.08),
        .max_ratio = declare_parameter("light.max_ratio", 0.4),
        .max_angle = declare_parameter("light.max_angle", 40.0),
        .min_area = declare_parameter("light.min_area", 8.0),
        .max_area = declare_parameter("light.max_area", -1.0),
        .min_quad_coverage = declare_parameter("light.min_quad_coverage", 0.6),
        .max_quad_coverage = declare_parameter("light.max_quad_coverage", 1.2),
        .max_opposite_length_ratio_diff =
            declare_parameter("light.max_opposite_length_ratio_diff", 0.35),
        .max_opposite_angle_diff_deg =
            declare_parameter("light.max_opposite_angle_diff_deg", 0.8),
        .poly_epsilon_ratio = declare_parameter("light.poly_epsilon_ratio", 0.02),
        .max_lights = static_cast<int>(declare_parameter("light.max_lights", 20)),
        .color_diff_thresh = static_cast<int>(declare_parameter("light.color_diff_thresh", 25)),
        .purple_intensity_thresh =
            static_cast<int>(declare_parameter("light.purple_intensity_thresh", 80))};

    Detector::ArmorParams a_params = {
        .min_light_ratio = declare_parameter("armor.min_light_ratio", 0.6),
        .min_center_distance = declare_parameter("armor.min_center_distance", 0.8),
        .max_center_distance = declare_parameter("armor.max_center_distance", 3.2),
        .max_angle = declare_parameter("armor.max_angle", 35.0),
        .max_horizontal_offset = declare_parameter("armor.max_horizontal_offset", 1.2),
        .max_parallel_angle_diff = declare_parameter("armor.max_parallel_angle_diff", 15.0),
        .min_width_ratio = declare_parameter("armor.min_width_ratio", 0.5),
        .max_collinear_dev = declare_parameter("armor.max_collinear_dev", 1.0),
        .max_spacing_ratio_diff = declare_parameter("armor.max_spacing_ratio_diff", 0.3),
        .max_adjacent_ratio_diff = declare_parameter("armor.max_adjacent_ratio_diff", 0.3)};

    auto detector = std::make_unique<Detector>(binary_thres, l_params, a_params);

    // Init Corrector
    bool use_subpix = this->declare_parameter("use_subpix", false);

    if (use_subpix) {
        LightSubpixCorrector::Params subpix_params{
            .win_size = static_cast<int>(declare_parameter("subpix.win_size", 3)),
            .zero_zone = static_cast<int>(declare_parameter("subpix.zero_zone", -1)),
            .max_iters = static_cast<int>(declare_parameter("subpix.max_iters", 20)),
            .epsilon = declare_parameter("subpix.epsilon", 0.01),
        };
        detector->subpix_corrector = std::make_unique<LightSubpixCorrector>(subpix_params);
    }

    // Set dynamic parameter callback
    on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&ArmorDetectorNode::onSetParameters, this, std::placeholders::_1));

    return detector;
}

void ArmorDetectorNode::initTrtDetector() {
    trt_params_.engine_path = declare_parameter(
        "trt.engine_path", std::string("package://armor_detector/model/armor.engine"));
    trt_params_.input_width = declare_parameter("trt.input_width", 640);
    trt_params_.input_height = declare_parameter("trt.input_height", 640);
    trt_params_.num_classes = declare_parameter("trt.num_classes", 3);
    trt_params_.conf_thres = declare_parameter("trt.conf_thres", 0.25);
    trt_params_.max_det = declare_parameter("trt.max_det", 100);
    trt_params_.input_rgb = declare_parameter("trt.input_rgb", true);
    trt_params_.letterbox = declare_parameter("trt.letterbox", true);
    trt_params_.roi_padding = declare_parameter("trt.roi_padding", 0.1);
    trt_class_id_red_ = declare_parameter("trt.class_id_red", 0);
    trt_class_id_blue_ = declare_parameter("trt.class_id_blue", 1);
    trt_class_id_purple_ = declare_parameter("trt.class_id_purple", 2);

    trt_params_.engine_path = utils::URLResolver::getResolvedPath(trt_params_.engine_path);

    trt_detector_ = std::make_unique<ArmorTrtDetector>(trt_params_, this->get_logger());
    if (!trt_detector_->isInitialized()) {
        RCLCPP_FATAL(this->get_logger(),
                     "TensorRT detector init failed. Exiting because TRT is mandatory.");
        throw std::runtime_error("TensorRT detector initialization failed");
    }
}

std::vector<Armor> ArmorDetectorNode::detectArmors(const cv::Mat &img,
                                                   const std_msgs::msg::Header &header,
                                                   const cv::Point2f &offset) {
    auto armors = detector_->detect(img);

    if (offset.x != 0.0F || offset.y != 0.0F) {
        for (auto &armor : armors) {
            auto apply_offset = [&](Light &light) { light.translate(offset); };
            apply_offset(armor.top_light);
            apply_offset(armor.bottom_light);
            armor.center = (armor.top_light.center + armor.bottom_light.center) / 2.0F;
        }
    }

    return armors;
}

bool ArmorDetectorNode::mapTrtClassToColor(int class_id, utils::EnemyColor &color) const noexcept {
    if (class_id == trt_class_id_red_) {
        color = utils::EnemyColor::RED;
        return true;
    }
    if (class_id == trt_class_id_blue_) {
        color = utils::EnemyColor::BLUE;
        return true;
    }
    if (class_id == trt_class_id_purple_) {
        color = utils::EnemyColor::PURPLE;
        return true;
    }
    return false;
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
        } else if (param.get_name() == "light.min_area") {
            detector_->light_params.min_area = param.as_double();
        } else if (param.get_name() == "light.max_area") {
            detector_->light_params.max_area = param.as_double();
        } else if (param.get_name() == "light.min_quad_coverage") {
            detector_->light_params.min_quad_coverage = param.as_double();
        } else if (param.get_name() == "light.max_quad_coverage") {
            detector_->light_params.max_quad_coverage = param.as_double();
        } else if (param.get_name() == "light.max_opposite_length_ratio_diff") {
            detector_->light_params.max_opposite_length_ratio_diff = param.as_double();
        } else if (param.get_name() == "light.max_opposite_angle_diff_deg") {
            detector_->light_params.max_opposite_angle_diff_deg = param.as_double();
        } else if (param.get_name() == "light.poly_epsilon_ratio") {
            detector_->light_params.poly_epsilon_ratio = param.as_double();
        } else if (param.get_name() == "light.max_lights") {
            detector_->light_params.max_lights = param.as_int();
        } else if (param.get_name() == "light.color_diff_thresh") {
            detector_->light_params.color_diff_thresh = param.as_int();
        } else if (param.get_name() == "light.purple_intensity_thresh") {
            detector_->light_params.purple_intensity_thresh = param.as_int();
        } else if (param.get_name() == "armor.min_light_ratio") {
            detector_->armor_params.min_light_ratio = param.as_double();
        } else if (param.get_name() == "armor.min_center_distance") {
            detector_->armor_params.min_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_center_distance") {
            detector_->armor_params.max_center_distance = param.as_double();
        } else if (param.get_name() == "armor.max_angle") {
            detector_->armor_params.max_angle = param.as_double();
        } else if (param.get_name() == "armor.max_horizontal_offset") {
            detector_->armor_params.max_horizontal_offset = param.as_double();
        } else if (param.get_name() == "armor.max_parallel_angle_diff") {
            detector_->armor_params.max_parallel_angle_diff = param.as_double();
        } else if (param.get_name() == "armor.min_width_ratio") {
            detector_->armor_params.min_width_ratio = param.as_double();
        } else if (param.get_name() == "armor.max_collinear_dev") {
            detector_->armor_params.max_collinear_dev = param.as_double();
        } else if (param.get_name() == "armor.max_spacing_ratio_diff") {
            detector_->armor_params.max_spacing_ratio_diff = param.as_double();
        } else if (param.get_name() == "armor.max_adjacent_ratio_diff") {
            detector_->armor_params.max_adjacent_ratio_diff = param.as_double();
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
    armor_marker_.action =
        armor_msg_ == aerial_interfaces::msg::Armor() ? Marker::DELETEALL : Marker::ADD;
    marker_array_.markers.emplace_back(armor_marker_);
    marker_pub_->publish(marker_array_);
}

}  // namespace armor_detector

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(armor_detector::ArmorDetectorNode)
