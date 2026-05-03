#include <camera_driver.hpp>
#include <chrono>
#include <iomanip>
#include <opencv2/imgproc.hpp>
#include <sstream>

#include "CameraParams.h"
#include "MvCameraControl.h"
#include "MvErrorDefine.h"
#include "MvObsoleteInterfaces.h"

namespace camera_driver {
void CameraDriverNode::destroyCameraThread(void* handle) {
    RCLCPP_INFO(this->get_logger(), "Destroying camera thread...");

    // Stop capture thread
    if (capture_thread_.joinable()) {
        camera_thread_alive_.store(false);
        capture_thread_.join();
        RCLCPP_INFO(this->get_logger(), "Capture thread destroyed.");
    }

    // Stop recording thread
    if (recording_thread_.joinable()) {
        recording_thread_alive_.store(false);
        // Notify recording thread to exit
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            queue_condition_.notify_all();
        }
        recording_thread_.join();
        RCLCPP_INFO(this->get_logger(), "Recording thread destroyed.");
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
    }

    // Stop camera grabbing
    if (handle) {
        MV_CC_StopGrabbing(handle);
        RCLCPP_INFO(this->get_logger(), "Camera grabbing stopped.");
    }

    RCLCPP_INFO(this->get_logger(), "Camera thread destroyed!");
}

void CameraDriverNode::createCameraThread(void* handle) {
    // Get camera infomation
    img_info_ = MV_IMAGE_BASIC_INFO();
    image_msg_ = sensor_msgs::msg::Image();
    MV_CC_GetImageInfo(handle, &img_info_);
    image_msg_.data.reserve(img_info_.nHeightMax * img_info_.nWidthMax * 3);

    // Record image if enabled
    if (record_) {
        try {
            createRecorder();
            // Initialize frame skip counter
            frame_skip_counter_ = 0;
            RCLCPP_INFO(this->get_logger(),
                        "Recording: skip every %d frames (record 1 out of %d frames)",
                        frame_skip_interval_, frame_skip_interval_);

            // Start recording thread
            if (recording_thread_.joinable()) {
                recording_thread_alive_.store(false);
                queue_condition_.notify_all();
                recording_thread_.join();
            }
            frames_recorded_ = 0;

            recording_thread_ = std::thread{[this]() -> void {
                recording_thread_alive_.store(true);
                while (recording_thread_alive_.load()) {
                    std::unique_lock<std::mutex> lock(queue_mutex_);
                    queue_condition_.wait(lock, [this] {
                        return !frame_queue_.empty() || !recording_thread_alive_.load();
                    });

                    while (!frame_queue_.empty() && recording_thread_alive_.load()) {
                        cv::Mat frame = frame_queue_.front();
                        frame_queue_.pop();
                        lock.unlock();

                        if (video_writer_.isOpened()) {
                            try {
                                // Add ROS timestamp to frame
                                cv::putText(frame, std::to_string(this->now().seconds()),
                                            cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                            cv::Scalar(0, 255, 0), 1);

                                // Add exposure time and gain parameters
                                double exposure_time, gain;
                                this->get_parameter("ExposureTime", exposure_time);
                                this->get_parameter("Gain", gain);

                                std::stringstream exp_gain_ss;
                                exp_gain_ss << std::fixed << std::setprecision(1)
                                            << "Exp:" << exposure_time << " Gain:" << gain;
                                cv::putText(frame, exp_gain_ss.str(), cv::Point(10, 50),
                                            cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0),
                                            1);

                                video_writer_.write(frame);

                                if (++frames_recorded_ >= max_frames_) {
                                    createRecorder();
                                    frames_recorded_ = 0;
                                }
                            } catch (const cv::Exception& e) {
                                RCLCPP_ERROR(this->get_logger(), "Failed to write frame: %s",
                                             e.what());
                            }
                        }
                        lock.lock();
                    }
                }

                // Process remaining frames when shutting down
                RCLCPP_INFO(this->get_logger(),
                            "Recording thread shutting down, processing "
                            "remaining frames...");
                std::unique_lock<std::mutex> lock(queue_mutex_);
                int remaining_frames = frame_queue_.size();
                while (!frame_queue_.empty()) {
                    cv::Mat frame = frame_queue_.front();
                    frame_queue_.pop();
                    if (video_writer_.isOpened()) {
                        video_writer_.write(frame);
                    }
                }
                RCLCPP_INFO(this->get_logger(),
                            "Recording thread processed %d remaining frames "
                            "and exited.",
                            remaining_frames);
            }};
        } catch (const cv::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open video writer: %s", e.what());
            record_ = false;
        }
    }

    MV_CC_StartGrabbing(camera_handle_);

    // Destroy if thread is alive and ensure it's completely stopped
    if (capture_thread_.joinable()) {
        camera_thread_alive_.store(false);  // Signal old thread to stop
        capture_thread_.join();             // Wait for old thread to completely finish
        RCLCPP_INFO(this->get_logger(), "Old capture thread joined successfully.");
    }

    // Now it's safe to create new thread
    capture_thread_ = std::thread{[this]() -> void {
        MV_FRAME_OUT out_frame;

        RCLCPP_INFO(this->get_logger(), "Publishing image!");

        // image_msg_.header.frame_id = camera_name_ + "_optical_frame";
        image_msg_.header.frame_id = "camera_optical_frame";
        image_msg_.encoding = "rgb8";
        image_msg_.data.reserve(img_info_.nHeightValue * img_info_.nWidthValue * 3);

        camera_thread_alive_.store(true);
        while (rclcpp::ok() && camera_thread_alive_.load()) {
            nRet = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000);
            image_msg_.header.stamp = this->now();
            if (MV_OK == nRet) {
                // OpenCV Bayer → RGB conversion
                cv::Mat bayer(out_frame.stFrameInfo.nHeight, out_frame.stFrameInfo.nWidth,
                              CV_8UC1, out_frame.pBufAddr);
                cv::Mat rgb;
                int bayer_code = -1;
                switch (out_frame.stFrameInfo.enPixelType) {
                    case PixelType_Gvsp_BayerGR8: bayer_code = cv::COLOR_BayerGR2BGR; break;
                    case PixelType_Gvsp_BayerRG8: bayer_code = cv::COLOR_BayerRG2BGR; break;
                    case PixelType_Gvsp_BayerGB8: bayer_code = cv::COLOR_BayerGB2BGR; break;
                    case PixelType_Gvsp_BayerBG8: bayer_code = cv::COLOR_BayerBG2BGR; break;
                    default:
                        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                             "Unsupported pixel type: 0x%lx", (unsigned long)out_frame.stFrameInfo.enPixelType);
                        bayer_code = cv::COLOR_BayerBG2BGR;  // fallback
                        break;
                }
                cv::cvtColor(bayer, rgb, bayer_code);

                image_msg_.height = rgb.rows;
                image_msg_.width = rgb.cols;
                image_msg_.step = rgb.cols * 3;
                image_msg_.data.assign(rgb.data, rgb.data + rgb.total() * 3);

                if (record_) {
                    // Frame rate control - only record every N frames
                    if (++frame_skip_counter_ >= frame_skip_interval_) {
                        frame_skip_counter_ = 0;  // Reset counter

                        try {
                            // Convert RGB to BGR for recording (non-blocking)
                            cv::Mat frame(image_msg_.height, image_msg_.width, CV_8UC3);
                            // Direct RGB to BGR conversion without cv_bridge
                            const uint8_t* src_data = image_msg_.data.data();
                            uint8_t* dst_data = frame.data;
                            size_t pixel_count = image_msg_.height * image_msg_.width;

                            for (size_t i = 0; i < pixel_count; ++i) {
                                dst_data[i * 3 + 0] = src_data[i * 3 + 2];  // B
                                dst_data[i * 3 + 1] = src_data[i * 3 + 1];  // G
                                dst_data[i * 3 + 2] = src_data[i * 3 + 0];  // R
                            }

                            // Add frame to queue for async processing
                            {
                                std::lock_guard<std::mutex> lock(queue_mutex_);
                                if (frame_queue_.size() < 10) {  // Limit queue size to prevent
                                                                 // memory issues
                                    frame_queue_.push(frame.clone());
                                    queue_condition_.notify_one();
                                } else {
                                    // Drop frame if queue is full - use atomic
                                    // counter
                                    static std::atomic<int> drop_count{0};
                                    if (++drop_count % 30 == 0) {  // Log every 30 dropped frames
                                        RCLCPP_WARN(this->get_logger(),
                                                    "Recording queue full, "
                                                    "dropped %d frames",
                                                    drop_count.load());
                                    }
                                }
                            }
                        } catch (const cv::Exception& e) {
                            RCLCPP_ERROR(this->get_logger(),
                                         "Failed to convert image for recording: %s", e.what());
                            record_ = false;
                        }
                    }
                }

                camera_info_msg_.header = image_msg_.header;

                image_pub_->publish(image_msg_);
                camera_info_pub_->publish(camera_info_msg_);

                MV_CC_FreeImageBuffer(camera_handle_, &out_frame);
                fail_conut_ = 0;
            } else {
                RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet);
                fail_conut_++;
            }

            if (fail_conut_ > 3) {
                RCLCPP_FATAL(this->get_logger(), "Camera failed!");
                camera_thread_alive_.store(false);  // Ensure thread can exit
                // Use async way to call shutdown, avoid blocking
                std::thread([]() {
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    rclcpp::shutdown();
                }).detach();
                break;  // Exit thread loop
            }
        }
        RCLCPP_INFO(this->get_logger(), "Capture thread exiting...");
    }};
}

void CameraDriverNode::createRecorder() {
    if (video_writer_.isOpened()) {
        video_writer_.release();
        RCLCPP_INFO(this->get_logger(), "Recording stopped.");
    }

    // Get timestamp
    auto now = std::chrono::system_clock::now();
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);
    std::tm* now_tm = std::localtime(&now_time_t);
    std::stringstream ss;
    ss << std::put_time(now_tm, "%Y-%m-%d_%H-%M-%S");

    std::string filename = ss.str() + ".avi";

    // Ensure the directory exists
    std::filesystem::create_directories(record_path_);

    video_writer_.open(record_path_ + filename, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps_,
                       cv::Size(img_info_.nWidthValue, img_info_.nHeightValue), true);
    RCLCPP_INFO(this->get_logger(), "Recording started (skip interval: %d).", frame_skip_interval_);
}
void CameraDriverNode::declareParameters() {
    rcl_interfaces::msg::ParameterDescriptor param_desc;
    MVCC_FLOATVALUE f_value;
    param_desc.integer_range.resize(1);
    param_desc.integer_range[0].step = 1;
    param_desc.floating_point_range.resize(1);

    if (MV_OK != nRet) {
        printf("MV_CC_SetTriggerMode fail! nRet [%x]\n", nRet);
    }

    // Exposure time
    param_desc.description = "Exposure time in microseconds";
    MV_CC_GetExposureTime(camera_handle_, &f_value);
    param_desc.floating_point_range[0].from_value = f_value.fMin;
    param_desc.floating_point_range[0].to_value = f_value.fMax;
    double exposure_time =
        this->declare_parameter<double>("ExposureTime", f_value.fCurValue, param_desc);
    MV_CC_SetExposureTime(camera_handle_, exposure_time);

    // Gain
    param_desc.description = "Gain";
    MV_CC_GetGain(camera_handle_, &f_value);
    param_desc.floating_point_range[0].from_value = f_value.fMin;
    param_desc.floating_point_range[0].to_value = f_value.fMax;
    double gain = this->declare_parameter<double>("Gain", f_value.fCurValue, param_desc);
    MV_CC_SetGain(camera_handle_, gain);
    MV_CC_SetBalanceWhiteAuto(camera_handle_, 2);  // Once

    RCLCPP_INFO(this->get_logger(), "Parameters declared successfully!");
}

rcl_interfaces::msg::SetParametersResult CameraDriverNode::parametersCallback(
    const std::vector<rclcpp::Parameter>& parameters) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto& param : parameters) {
        int status = MV_E_UNKNOW;

        if (param.get_name() != "ExposureTime" && param.get_name() != "Gain") {
            result.successful = false;
            result.reason = "Parameter not supported: " + param.get_name();
            RCLCPP_ERROR(this->get_logger(), "%s", result.reason.c_str());
            continue;
        }
        if (param.get_name() == "ExposureTime") {
            status = MV_CC_SetExposureTime(camera_handle_, param.as_double());
        }
        if (param.get_name() == "Gain") {
            status = MV_CC_SetGain(camera_handle_, param.as_double());
        }

        if (MV_OK != status) {
            result.successful = false;
            result.reason =
                "Failed to set " + param.get_name() + ", status = " + std::to_string(status);
            RCLCPP_ERROR(this->get_logger(), "STATUS ERROR: 0x%x", status);
        } else {
            if (param.get_type() == 2) {
                RCLCPP_INFO(this->get_logger(), "%s: %ld", param.get_name().c_str(),
                            param.as_int());
            } else if (param.get_type() == 3) {
                RCLCPP_INFO(this->get_logger(), "%s: %.1lf", param.get_name().c_str(),
                            param.as_double());
            } else {
                RCLCPP_ERROR(this->get_logger(), "PARAMETER TYPE ERROR!");
            }
        }
    }
    return result;
}
}  // namespace camera_driver