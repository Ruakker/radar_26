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

#ifndef ARMOR_DETECTOR_DETECTOR_NODE_HPP_
#define ARMOR_DETECTOR_DETECTOR_NODE_HPP_

// ros2
#include <image_transport/image_transport.hpp>
#include <image_transport/publisher.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>
// std
#include <memory>
#include <string>
#include <vector>
// project
#include "armor_detector/armor_detector.hpp"
#include "armor_detector/armor_pose_estimator.hpp"
#include "armor_detector/pose_trt_detector.hpp"
#include "aerial_interfaces/msg/armor.hpp"

namespace armor_detector {

enum class DetectorMode {
    TRADITIONAL,  // 纯传统 CV 检测
    POSE_NET,     // 纯神经网络 Pose 检测
};

class ArmorDetectorNode : public rclcpp::Node {
   public:
    ArmorDetectorNode(const rclcpp::NodeOptions &options);

   private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg);

    std::unique_ptr<Detector> initDetector();
    void initPoseDetector();

    std::vector<Armor> detectArmors(const cv::Mat &img, const std_msgs::msg::Header &header,
                                   const cv::Point2f &offset = cv::Point2f(0.0F, 0.0F));

    void createDebugPublishers() noexcept;
    void destroyDebugPublishers() noexcept;

    // Dynamic Parameter (传统 CV 模式的热调参)
    rcl_interfaces::msg::SetParametersResult onSetParameters(
        std::vector<rclcpp::Parameter> parameters);
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_callback_handle_;

    // 检测模式
    DetectorMode mode_;

    // 传统 CV 检测器
    std::unique_ptr<Detector> detector_;

    // 检测颜色（仅传统模式）
    std::vector<utils::EnemyColor> detect_colors;

    // Pose 神经网络检测器
    PoseTrtDetector::Params pose_params_;
    std::unique_ptr<PoseTrtDetector> pose_detector_;

    // Detected armor publisher
    aerial_interfaces::msg::Armor armor_msg_;
    rclcpp::Publisher<aerial_interfaces::msg::Armor>::SharedPtr armor_pub_;

    // PnP validation (仅传统模式)
    std::unique_ptr<ArmorPoseEstimator> armor_pose_estimator_;
    std::shared_ptr<sensor_msgs::msg::CameraInfo> cam_info_;

    // Camera intrinsics (extracted from camera_info)
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
    double fx_{0.0}, fy_{0.0}, cx_{0.0}, cy_{0.0};

    // Configurable aim point (-1 means use camera center)
    double aim_x_{-1.0}, aim_y_{-1.0};

    // 激光标定参数 (修正激光轴与光轴不平行)
    bool laser_cal_enabled_{false};
    double min_area_{0.0}, max_area_{0.0};
    double area_a_{0.0}, aim_x_a_{0.0}, aim_y_a_{0.0};
    double area_b_{0.0}, aim_x_b_{0.0}, aim_y_b_{0.0};

    // 基于检测框面积计算动态瞄准点 (1/√area 线性插值, area clamp 到 [min, max])
    std::pair<double, double> computeLaserAimPoint(double area) const;

    // Image subscription
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;

    // Debug information
    bool debug_;
    std::shared_ptr<rclcpp::ParameterEventHandler> debug_param_sub_;
    std::shared_ptr<rclcpp::ParameterCallbackHandle> debug_cb_handle_;
    image_transport::Publisher binary_img_pub_;
    image_transport::Publisher result_img_pub_;
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR_DETECTOR_NODE_HPP_
