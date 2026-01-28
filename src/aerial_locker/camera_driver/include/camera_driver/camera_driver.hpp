#include "MvCameraControl.h"
// std
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
// ROS
#include <cv_bridge/cv_bridge.h>

#include <camera_info_manager/camera_info_manager.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/detail/camera_info__struct.hpp>
#include <sensor_msgs/msg/image.hpp>
// OpenCV
#include <opencv2/opencv.hpp>

namespace camera_driver {
class CameraDriverNode : public rclcpp::Node {
   public:
    explicit CameraDriverNode(const rclcpp::NodeOptions& options);
    ~CameraDriverNode() override;

   private:
    void declareParameters();

    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters);

    void* camera_handle_;
    std::string camera_name_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    uint16_t width_;
    uint16_t height_;
    double exposure_time_;
    double gain_;

    void destroyCameraThread(void* handle);
    void createCameraThread(void* handle);

    // Release old recorder and create a new one
    void createRecorder();

    sensor_msgs::msg::Image image_msg_;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;

    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;

    // Whether to keep the camera thread alive
    std::atomic<bool> camera_thread_alive_;

    // Recorder
    bool record_;
    int max_frames_;
    int fps_;
    std::string record_path_;
    cv::VideoWriter video_writer_;

    // Recording frame rate control
    int frame_skip_interval_;  // Skip N frames then record 1 frame (e.g., 5
                               // means record every 5th frame)
    int frame_skip_counter_;   // Counter for frame skipping

    // Async recording
    std::thread recording_thread_;
    std::queue<cv::Mat> frame_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_condition_;
    std::atomic<bool> recording_thread_alive_;
    std::atomic<int> frames_recorded_;

    int nRet = MV_OK;
    MV_IMAGE_BASIC_INFO img_info_;

    MV_CC_PIXEL_CONVERT_PARAM convert_param_;

    int fail_conut_ = 0;
    std::thread capture_thread_;

    OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
};
}  // namespace camera_driver
