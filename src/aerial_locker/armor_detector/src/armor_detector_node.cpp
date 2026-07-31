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
#include <tuple>
#include <vector>
// ros2
#include <cv_bridge/cv_bridge.h>

#include <image_transport/image_transport.hpp>
#include <rclcpp/qos.hpp>
// third party
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
// project
#include "armor_detector/armor_detector_node.hpp"
#include "armor_detector/light_subpix_corrector.hpp"
#include "armor_detector/pose_trt_detector.hpp"
#include "armor_detector/types.hpp"
#include "utils/assert.hpp"
#include "utils/common.hpp"
#include "utils/url_resolver.hpp"

namespace armor_detector {
ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions &options)
    : Node("armor_detector", options) {
    RCLCPP_INFO(this->get_logger(), "Starting ArmorDetectorNode!");

    // 检测模式选择
    std::string mode_str = this->declare_parameter("detector_mode", "traditional");
    if (mode_str == "pose_net") {
        mode_ = DetectorMode::POSE_NET;
        initPoseDetector();
        RCLCPP_INFO(this->get_logger(), "Detection mode: POSE_NET (neural network)");
    } else {
        mode_ = DetectorMode::TRADITIONAL;
        detector_ = initDetector();
        RCLCPP_INFO(this->get_logger(), "Detection mode: TRADITIONAL (CV)");
    }

    // Armors Publisher
    armor_pub_ = this->create_publisher<aerial_interfaces::msg::Armor>("armor_detector/armor",
                                                                       rclcpp::SensorDataQoS());

    // Debug Publishers
    debug_ = this->declare_parameter("debug", true);
    if (debug_) {
        createDebugPublishers();
    }
    // Debug param change monitor
    debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    debug_cb_handle_ =
        debug_param_sub_->add_parameter_callback("debug", [this](const rclcpp::Parameter &p) {
            debug_ = p.as_bool();
            debug_ ? createDebugPublishers() : destroyDebugPublishers();
        });

    // 检测颜色（仅传统模式使用）
    std::vector<std::string> detect_color_str =
        declare_parameter("traditional.detect_color", std::vector<std::string>{"RED", "BLUE"});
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

    if (mode_ == DetectorMode::TRADITIONAL && !detect_colors.empty()) {
        detector_->detect_colors = detect_colors;
    }

    // Custom aim point (-1.0 = use camera center from camera_info)
    aim_x_ = this->declare_parameter("aim_x", -1.0);
    aim_y_ = this->declare_parameter("aim_y", -1.0);

    // 激光标定参数
    laser_cal_enabled_ = this->declare_parameter("laser_calibration.enabled", false);
    min_area_ = this->declare_parameter("laser_calibration.min_area", 2000.0);
    max_area_ = this->declare_parameter("laser_calibration.max_area", 30000.0);
    area_a_  = this->declare_parameter("laser_calibration.area_a", 5000.0);
    aim_x_a_ = this->declare_parameter("laser_calibration.aim_x_a", 1124.0);
    aim_y_a_ = this->declare_parameter("laser_calibration.aim_y_a", 916.0);
    area_b_  = this->declare_parameter("laser_calibration.area_b", 20000.0);
    aim_x_b_ = this->declare_parameter("laser_calibration.aim_x_b", 1100.0);
    aim_y_b_ = this->declare_parameter("laser_calibration.aim_y_b", 930.0);

    // Camera info subscription (两种模式都需要内参)
    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        "camera_info", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::SharedPtr camera_info) {
            fx_ = camera_info->k[0];
            fy_ = camera_info->k[4];
            cx_ = camera_info->k[2];
            cy_ = camera_info->k[5];
            cam_info_ = camera_info;
            // 仅在传统模式下创建 PnP 验证器
            if (mode_ == DetectorMode::TRADITIONAL) {
                armor_pose_estimator_ = std::make_unique<ArmorPoseEstimator>(cam_info_);
            }
            RCLCPP_INFO(this->get_logger(), "Camera intrinsics loaded: fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
                        fx_, fy_, cx_, cy_);
            cam_info_sub_.reset();
        });

    img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        "image_raw", rclcpp::SensorDataQoS(),
        std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));
}

void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg) {
    auto img_rgb = cv_bridge::toCvShare(img_msg, "rgb8")->image;
    auto img_bgr = cv_bridge::toCvShare(img_msg, "bgr8")->image;

    std::vector<Armor> armors;
    std::vector<PoseDetection> pose_detections;
    cv::Mat debug_img;
    if (debug_) {
        debug_img = img_rgb.clone();
    }

    armor_msg_.valid = false;
    armor_msg_.header = img_msg->header;
    double base_aim_x = (aim_x_ >= 0.0) ? aim_x_ : cx_;
    double base_aim_y = (aim_y_ >= 0.0) ? aim_y_ : cy_;
    double aim_x = base_aim_x;
    double aim_y = base_aim_y;
    double debug_det_area = 0.0;

    if (mode_ == DetectorMode::TRADITIONAL) {
        // ========== 路径 1: 纯传统 CV 检测 ==========
        armors = detectArmors(img_rgb, img_msg->header);

        if (debug_) {
            detector_->drawResults(debug_img);
        }

        // 要求至少 2 个装甲板 + PnP 重投影验证通过
        if (armors.size() >= 2) {
            // 按灯条面积取 top 2，然后按 center.x 左右排序
            if (armors.size() > 2) {
                std::nth_element(armors.begin(), armors.begin() + 2, armors.end(),
                                 [](const Armor &a1, const Armor &a2) {
                                     return a1.lights_area > a2.lights_area;
                                 });
                armors.erase(armors.begin() + 2, armors.end());
            }
            std::sort(armors.begin(), armors.end(),
                      [](const Armor &a, const Armor &b) { return a.center.x < b.center.x; });

            bool pnp_ok = false;
            if (armor_pose_estimator_ != nullptr) {
                pnp_ok = armor_pose_estimator_->validate(armors);
            }

            if (pnp_ok) {
                double center_x = (armors[0].center.x + armors[1].center.x) * 0.5;
                double center_y = (armors[0].center.y + armors[1].center.y) * 0.5;
                armor_msg_.center_x = center_x;
                armor_msg_.center_y = center_y;

                if (fx_ > 0.0 && fy_ > 0.0) {
                    // 计算动态瞄准点 (激光标定)
                    if (laser_cal_enabled_) {
                        double avg_area = (armors[0].lights_area + armors[1].lights_area) * 0.5;
                        debug_det_area = avg_area;
                        std::tie(aim_x, aim_y) = computeLaserAimPoint(avg_area);
                    } else {
                        aim_x = base_aim_x;
                        aim_y = base_aim_y;
                    }

                    double du = center_x - aim_x;
                    double dv = center_y - aim_y;
                    armor_msg_.yaw = std::atan2(du, fx_);
                    armor_msg_.pitch = std::atan2(dv, fy_);
                    armor_msg_.valid = true;
                }
            }
        }
    } else {
        // ========== 路径 2: 纯神经网络 Pose 检测 ==========
        pose_detections = pose_detector_->infer(img_bgr);

        if (!pose_detections.empty()) {
            // decodeDetections 已按置信度降序排序，直接取第一个
            const auto &best = pose_detections[0];
            armor_msg_.center_x = best.center.x;
            armor_msg_.center_y = best.center.y;

            // 计算动态瞄准点 (激光标定)
            double det_area = best.bbox.area();
            debug_det_area = det_area;
            if (laser_cal_enabled_) {
                std::tie(aim_x, aim_y) = computeLaserAimPoint(det_area);
            } else {
                aim_x = base_aim_x;
                aim_y = base_aim_y;
            }

            if (fx_ > 0.0 && fy_ > 0.0) {
                armor_msg_.yaw = std::atan2(best.center.x - aim_x, fx_);
                armor_msg_.pitch = std::atan2(best.center.y - aim_y, fy_);
                armor_msg_.valid = true;
            }

            if (debug_) {
                // 按类别选颜色: 0=grey(白色), 1=colored(绿色)
                const cv::Scalar color_by_cls[] = {
                    cv::Scalar(255, 255, 255),  // 0: grey
                    cv::Scalar(0, 255, 0),      // 1: colored
                };
                cv::Scalar color = color_by_cls[std::clamp(best.class_id, 0, 1)];

                // 绘制关键点
                cv::circle(debug_img, best.center, 5, color, -1);
                // 绘制包围框
                cv::rectangle(debug_img, best.bbox, color, 2);
                // 绘制置信度 + 面积标签
                std::ostringstream label;
                label << std::fixed << std::setprecision(2) << best.score
                      << " area=" << std::setprecision(0) << best.bbox.area();
                cv::putText(debug_img, label.str(),
                            cv::Point(static_cast<int>(best.bbox.x),
                                      std::max(0, static_cast<int>(best.bbox.y) - 5)),
                            cv::FONT_HERSHEY_SIMPLEX, 1.0, color, 2);
            }
        }
    }

    if (debug_) {
        auto final_time = this->now();
        auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;
        // 绘制瞄准点（红色）
        cv::circle(debug_img, cv::Point2f(aim_x, aim_y), 5, cv::Scalar(0, 0, 255), 2);
        // 绘制计算出的瞄准中心（绿色）
        if (armor_msg_.valid) {
            cv::circle(debug_img, cv::Point2f(armor_msg_.center_x, armor_msg_.center_y), 5,
                       cv::Scalar(0, 255, 0), 2);
            cv::line(debug_img, cv::Point2f(aim_x, aim_y),
                     cv::Point2f(armor_msg_.center_x, armor_msg_.center_y),
                     cv::Scalar(0, 255, 255), 1);
        }
        std::stringstream latency_ss;
        latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
        cv::putText(debug_img, latency_ss.str(), cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                    cv::Scalar(0, 255, 0), 2);
        // 标定状态提示
        if (laser_cal_enabled_) {
            std::ostringstream cal_ss;
            cal_ss << "cal: area=" << std::fixed << std::setprecision(0) << debug_det_area
                   << " aim=(" << static_cast<int>(aim_x) << "," << static_cast<int>(aim_y) << ")";
            cv::putText(debug_img, cal_ss.str(), cv::Point(10, 60),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 1);
        }
        result_img_pub_.publish(
            cv_bridge::CvImage(img_msg->header, "rgb8", debug_img).toImageMsg());
        if (mode_ == DetectorMode::TRADITIONAL) {
            binary_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img).toImageMsg());
        }
    }

    // 发布检测结果
    armor_pub_->publish(armor_msg_);
}

std::unique_ptr<Detector> ArmorDetectorNode::initDetector() {
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].step = 1;
    param_desc.integer_range[0].from_value = 0;
    param_desc.integer_range[0].to_value = 255;
    int binary_thres = declare_parameter("traditional.binary_thres", 160, param_desc);

    Detector::LightParams l_params = {
        .min_ratio = declare_parameter("traditional.light.min_ratio", 0.08),
        .max_ratio = declare_parameter("traditional.light.max_ratio", 0.4),
        .max_angle = declare_parameter("traditional.light.max_angle", 40.0),
        .min_area = declare_parameter("traditional.light.min_area", 8.0),
        .max_area = declare_parameter("traditional.light.max_area", -1.0),
        .min_quad_coverage = declare_parameter("traditional.light.min_quad_coverage", 0.6),
        .max_quad_coverage = declare_parameter("traditional.light.max_quad_coverage", 1.2),
        .max_opposite_length_ratio_diff =
            declare_parameter("traditional.light.max_opposite_length_ratio_diff", 0.35),
        .max_opposite_angle_diff_deg =
            declare_parameter("traditional.light.max_opposite_angle_diff_deg", 0.8),
        .poly_epsilon_ratio = declare_parameter("traditional.light.poly_epsilon_ratio", 0.02),
        .max_lights = static_cast<int>(declare_parameter("traditional.light.max_lights", 20)),
        .color_diff_thresh = static_cast<int>(declare_parameter("traditional.light.color_diff_thresh", 25)),
        .purple_intensity_thresh =
            static_cast<int>(declare_parameter("traditional.light.purple_intensity_thresh", 80))};

    Detector::ArmorParams a_params = {
        .min_light_ratio = declare_parameter("traditional.armor.min_light_ratio", 0.6),
        .min_center_distance = declare_parameter("traditional.armor.min_center_distance", 0.8),
        .max_center_distance = declare_parameter("traditional.armor.max_center_distance", 3.2),
        .max_angle = declare_parameter("traditional.armor.max_angle", 35.0),
        .max_horizontal_offset = declare_parameter("traditional.armor.max_horizontal_offset", 1.2),
        .max_parallel_angle_diff = declare_parameter("traditional.armor.max_parallel_angle_diff", 15.0),
        .min_width_ratio = declare_parameter("traditional.armor.min_width_ratio", 0.5),
        .max_collinear_dev = declare_parameter("traditional.armor.max_collinear_dev", 1.0),
        .max_spacing_ratio_diff = declare_parameter("traditional.armor.max_spacing_ratio_diff", 0.3),
        .max_adjacent_ratio_diff = declare_parameter("traditional.armor.max_adjacent_ratio_diff", 0.3)};

    auto detector = std::make_unique<Detector>(binary_thres, l_params, a_params);

    // Init Corrector
    bool use_subpix = this->declare_parameter("traditional.use_subpix", false);

    if (use_subpix) {
        LightSubpixCorrector::Params subpix_params{
            .win_size = static_cast<int>(declare_parameter("traditional.subpix.win_size", 3)),
            .zero_zone = static_cast<int>(declare_parameter("traditional.subpix.zero_zone", -1)),
            .max_iters = static_cast<int>(declare_parameter("traditional.subpix.max_iters", 20)),
            .epsilon = declare_parameter("traditional.subpix.epsilon", 0.01),
        };
        detector->subpix_corrector = std::make_unique<LightSubpixCorrector>(subpix_params);
    }

    // Set dynamic parameter callback（仅传统模式支持热调参）
    on_set_parameters_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&ArmorDetectorNode::onSetParameters, this, std::placeholders::_1));

    return detector;
}

void ArmorDetectorNode::initPoseDetector() {
    pose_params_.engine_path = declare_parameter(
        "pose_net.engine_path", std::string("package://armor_detector/model/pose.engine"));
    pose_params_.input_width = declare_parameter("pose_net.input_width", 640);
    pose_params_.input_height = declare_parameter("pose_net.input_height", 640);
    pose_params_.conf_thres = declare_parameter("pose_net.conf_thres", 0.3);
    pose_params_.max_det = declare_parameter("pose_net.max_det", 1);
    pose_params_.input_rgb = declare_parameter("pose_net.input_rgb", true);
    pose_params_.letterbox = declare_parameter("pose_net.letterbox", true);

    pose_params_.engine_path = utils::URLResolver::getResolvedPath(pose_params_.engine_path);

    pose_detector_ = std::make_unique<PoseTrtDetector>(pose_params_, this->get_logger());
    if (!pose_detector_->isInitialized()) {
        RCLCPP_FATAL(this->get_logger(),
                     "Pose TensorRT detector init failed. Exiting because pose_net mode requires it.");
        throw std::runtime_error("Pose TensorRT detector initialization failed");
    }

    RCLCPP_INFO(this->get_logger(), "Pose TensorRT detector initialized: %s",
                pose_params_.engine_path.c_str());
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

rcl_interfaces::msg::SetParametersResult ArmorDetectorNode::onSetParameters(
    std::vector<rclcpp::Parameter> parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto &param : parameters) {
        if (param.get_name() == "traditional.binary_thres") {
            detector_->binary_thres = param.as_int();
        } else if (param.get_name() == "traditional.light.min_ratio") {
            detector_->light_params.min_ratio = param.as_double();
        } else if (param.get_name() == "traditional.light.max_ratio") {
            detector_->light_params.max_ratio = param.as_double();
        } else if (param.get_name() == "traditional.light.max_angle") {
            detector_->light_params.max_angle = param.as_double();
        } else if (param.get_name() == "traditional.light.min_area") {
            detector_->light_params.min_area = param.as_double();
        } else if (param.get_name() == "traditional.light.max_area") {
            detector_->light_params.max_area = param.as_double();
        } else if (param.get_name() == "traditional.light.min_quad_coverage") {
            detector_->light_params.min_quad_coverage = param.as_double();
        } else if (param.get_name() == "traditional.light.max_quad_coverage") {
            detector_->light_params.max_quad_coverage = param.as_double();
        } else if (param.get_name() == "traditional.light.max_opposite_length_ratio_diff") {
            detector_->light_params.max_opposite_length_ratio_diff = param.as_double();
        } else if (param.get_name() == "traditional.light.max_opposite_angle_diff_deg") {
            detector_->light_params.max_opposite_angle_diff_deg = param.as_double();
        } else if (param.get_name() == "traditional.light.poly_epsilon_ratio") {
            detector_->light_params.poly_epsilon_ratio = param.as_double();
        } else if (param.get_name() == "traditional.light.max_lights") {
            detector_->light_params.max_lights = param.as_int();
        } else if (param.get_name() == "traditional.light.color_diff_thresh") {
            detector_->light_params.color_diff_thresh = param.as_int();
        } else if (param.get_name() == "traditional.light.purple_intensity_thresh") {
            detector_->light_params.purple_intensity_thresh = param.as_int();
        } else if (param.get_name() == "traditional.armor.min_light_ratio") {
            detector_->armor_params.min_light_ratio = param.as_double();
        } else if (param.get_name() == "traditional.armor.min_center_distance") {
            detector_->armor_params.min_center_distance = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_center_distance") {
            detector_->armor_params.max_center_distance = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_angle") {
            detector_->armor_params.max_angle = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_horizontal_offset") {
            detector_->armor_params.max_horizontal_offset = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_parallel_angle_diff") {
            detector_->armor_params.max_parallel_angle_diff = param.as_double();
        } else if (param.get_name() == "traditional.armor.min_width_ratio") {
            detector_->armor_params.min_width_ratio = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_collinear_dev") {
            detector_->armor_params.max_collinear_dev = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_spacing_ratio_diff") {
            detector_->armor_params.max_spacing_ratio_diff = param.as_double();
        } else if (param.get_name() == "traditional.armor.max_adjacent_ratio_diff") {
            detector_->armor_params.max_adjacent_ratio_diff = param.as_double();
        }
    }
    return result;
}

std::pair<double, double> ArmorDetectorNode::computeLaserAimPoint(double area) const {
    // clamp area 到有效范围
    double a = std::clamp(area, min_area_, max_area_);
    // 距离 ∝ 1/√area，因此用 1/√area 作为插值自变量
    double inv_sqrt = 1.0 / std::sqrt(a);
    double inv_sqrt_a = 1.0 / std::sqrt(area_a_);
    double inv_sqrt_b = 1.0 / std::sqrt(area_b_);
    if (inv_sqrt_b == inv_sqrt_a) {
        return {aim_x_a_, aim_y_a_};
    }
    double t = (inv_sqrt - inv_sqrt_a) / (inv_sqrt_b - inv_sqrt_a);
    double ax = aim_x_a_ + t * (aim_x_b_ - aim_x_a_);
    double ay = aim_y_a_ + t * (aim_y_b_ - aim_y_a_);
    return {ax, ay};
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

}  // namespace armor_detector

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(armor_detector::ArmorDetectorNode)
