#include "CameraParams.h"
#include "MvCameraControl.h"
#include "camera_driver.hpp"

namespace camera_driver {
CameraDriverNode::CameraDriverNode(const rclcpp::NodeOptions &options)
    : Node("camera_driver", options) {
    RCLCPP_INFO(this->get_logger(), "Starting CameraDriverNode!");

    MV_CC_Initialize();
    camera_thread_alive_.store(false);
    recording_thread_alive_.store(false);

    MV_CC_DEVICE_INFO_LIST st_device_list;
    MV_CC_DEVICE_INFO* p_device_info = nullptr;
    // enum device
    nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &st_device_list);

    camera_name_ = this->declare_parameter("CameraName", "gimbal");

    // Enumerate devices and find the one with the specified name
    do {
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &st_device_list);
        if (nRet != MV_OK) {
            RCLCPP_ERROR(this->get_logger(), "Enum Devices failed! nRet [0x%x]", nRet);
            continue;
        }
        for (unsigned int i = 0; i < st_device_list.nDeviceNum; ++i) {
            std::string current_name = reinterpret_cast<char *>(
                st_device_list.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chUserDefinedName);
            if (current_name == camera_name_) {
                p_device_info = st_device_list.pDeviceInfo[i];
                break;
            }
        }
        if (p_device_info == nullptr) {
            RCLCPP_ERROR(this->get_logger(), "No device found with name: %s", camera_name_.c_str());
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    } while (p_device_info == nullptr);

    // Create handle
    MV_CC_CreateHandle(&camera_handle_, p_device_info);
    MV_CC_OpenDevice(camera_handle_);
    RCLCPP_INFO(this->get_logger(), "Create handle for camera: %s",
                p_device_info->SpecialInfo.stUsb3VInfo.chSerialNumber);

    // Set continuous acquisition mode (disable trigger)
    nRet = MV_CC_SetEnumValue(camera_handle_, "TriggerMode", 0);
    if (MV_OK != nRet) {
        RCLCPP_ERROR(this->get_logger(), "Set TriggerMode to Off failed! nRet [0x%x]", nRet);
    } else {
        RCLCPP_INFO(this->get_logger(), "TriggerMode set to Off (continuous).");
    }

    // Recording parameters
    record_ = this->declare_parameter("Record", false);
    max_frames_ = this->declare_parameter("MaxFrames", 2500);
    frame_skip_interval_ = this->declare_parameter("FrameSkipInterval", 10);
    fps_ = this->declare_parameter("FPS", 30);
    record_path_ = this->declare_parameter("Path", "/home/hero/projects/record/");
    if (record_path_.back() != '/') {
        record_path_ += '/';
    }

    image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
        "image_raw", rclcpp::SensorDataQoS());
    camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>(
        "camera_info", rclcpp::SensorDataQoS());

    // Load camera info
    auto camera_info_manager =
        std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
    std::string camera_info_url = "package://camera_driver/config/camera_info.yaml";
    if (camera_info_manager->validateURL(camera_info_url)) {
        camera_info_manager->loadCameraInfo(camera_info_url);
        camera_info_msg_ = camera_info_manager->getCameraInfo();
    } else {
        RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
    }

    declareParameters();

    params_callback_handle_ = this->add_on_set_parameters_callback(
        std::bind(&CameraDriverNode::parametersCallback, this, std::placeholders::_1));

    createCameraThread(camera_handle_);
}

CameraDriverNode::~CameraDriverNode() {
    RCLCPP_INFO(this->get_logger(), "CameraDriverNode destructor called!");

    // First stop all flag bits - use atomic operations
    camera_thread_alive_.store(false);
    recording_thread_alive_.store(false);

    // Wait for capture_thread_ to finish
    if (capture_thread_.joinable()) {
        RCLCPP_INFO(this->get_logger(), "Waiting for capture thread to join...");
        capture_thread_.join();
        RCLCPP_INFO(this->get_logger(), "Capture thread joined.");
    }

    // Stop recording thread
    if (recording_thread_.joinable()) {
        RCLCPP_INFO(this->get_logger(), "Waiting for recording thread to join...");
        // Notify recording thread to exit
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            queue_condition_.notify_all();
        }
        recording_thread_.join();
        RCLCPP_INFO(this->get_logger(), "Recording thread joined.");
    }

    // Release recording resources
    if (video_writer_.isOpened()) {
        video_writer_.release();
        RCLCPP_INFO(this->get_logger(), "Recording stopped.");
    }

    // Clear recording queue
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        while (!frame_queue_.empty()) {
            frame_queue_.pop();
        }
        RCLCPP_INFO(this->get_logger(), "Frame queue cleared.");
    }

    // Release camera resources
    if (camera_handle_) {
        MV_CC_StopGrabbing(camera_handle_);
        MV_CC_CloseDevice(camera_handle_);
        MV_CC_DestroyHandle(&camera_handle_);
        camera_handle_ = nullptr;
    }

    // Finally cleanup camera driver
    MV_CC_Finalize();
    RCLCPP_INFO(this->get_logger(), "CamdrvNode destroyed!");
}
}  // namespace camera_driver

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(camera_driver::CameraDriverNode)
