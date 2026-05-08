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
#include <tf2_ros/buffer.h>
#include <tf2_ros/buffer_interface.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <image_transport/publisher.hpp>
#include <image_transport/subscriber_filter.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
// std
#include <memory>
#include <string>
#include <vector>
// project
#include "armor_detector/armor_detector.hpp"
#include "armor_detector/armor_pose_estimator.hpp"
#include "armor_detector/armor_trt_detector.hpp"
#include "aerial_interfaces/msg/target.hpp"

namespace armor_detector {

// Armor Detector Node
// Subscribe to the image topic, run the armor detection alogorithm and publish
// the detected armors
class ArmorDetectorNode : public rclcpp::Node {
   public:
    ArmorDetectorNode(const rclcpp::NodeOptions &options);

   private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg);

    void updateCameraInfo();

    std::unique_ptr<Detector> initDetector();
    void initTrtDetector();

    std::vector<Armor> detectArmors(const cv::Mat &img, const std_msgs::msg::Header &header,
                                   const cv::Point2f &offset = cv::Point2f(0.0F, 0.0F));

    bool mapTrtClassToColor(int class_id, utils::EnemyColor &color) const noexcept;

    void createDebugPublishers() noexcept;
    void destroyDebugPublishers() noexcept;

    void publishMarkers() noexcept;

    // Dynamic Parameter
    rcl_interfaces::msg::SetParametersResult onSetParameters(
        std::vector<rclcpp::Parameter> parameters);
    rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_callback_handle_;

    // Armor Detector
    std::unique_ptr<Detector> detector_;

    // Detect colors
    std::vector<utils::EnemyColor> detect_colors;

    // Detection mode
    bool use_trt_{false};

    // TensorRT detector (ROI pre-detect)
    ArmorTrtDetector::Params trt_params_;
    std::unique_ptr<ArmorTrtDetector> trt_detector_;
    int trt_class_id_red_{0};
    int trt_class_id_blue_{1};
    int trt_class_id_purple_{2};

    // Pose Solver
    bool use_ba_;
    std::unique_ptr<ArmorPoseEstimator> armor_pose_estimator_;

    // Detected armor publisher
    aerial_interfaces::msg::Armor armor_msg_;
    rclcpp::Publisher<aerial_interfaces::msg::Armor>::SharedPtr armor_pub_;

    // Visualization marker publisher
    visualization_msgs::msg::Marker armor_marker_;
    visualization_msgs::msg::MarkerArray marker_array_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

    // Camera info part
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
    cv::Point2f cam_center_;
    std::shared_ptr<sensor_msgs::msg::CameraInfo> cam_info_;
    cv::Point2f cam_img_offset_;

    // Image subscription
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr img_sub_control_srv_;

    // ReceiveData subscripiton
    std::string odom_frame_;
    Eigen::Matrix3d imu_to_camera_;
    std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;

    // Debug information
    bool debug_;
    std::shared_ptr<rclcpp::ParameterEventHandler> debug_param_sub_;
    std::shared_ptr<rclcpp::ParameterCallbackHandle> debug_cb_handle_;
    image_transport::Publisher binary_img_pub_;
    image_transport::Publisher result_img_pub_;
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR_DETECTOR_NODE_HPP_
