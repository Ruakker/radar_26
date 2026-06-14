#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

using namespace std::chrono_literals;

class VideoPlayerNode : public rclcpp::Node {
public:
    VideoPlayerNode() : Node("video_player") {
        auto video_path = this->declare_parameter<std::string>("video_path", "");
        auto fps = this->declare_parameter<double>("fps", 20.0);
        auto camera_info_path = this->declare_parameter<std::string>("camera_info_path", "");
        auto loop = this->declare_parameter<bool>("loop", true);

        if (video_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "video_path parameter is required");
            return;
        }

        fps_ = fps;
        loop_ = loop;

        // Load camera_info
        camera_info_manager::CameraInfoManager info_mgr(this, "gimbal_camera");
        if (!camera_info_path.empty()) {
            std::string url = "file://" + camera_info_path;
            if (info_mgr.validateURL(url)) {
                info_mgr.loadCameraInfo(url);
                camera_info_msg_ = info_mgr.getCameraInfo();
                RCLCPP_INFO(this->get_logger(), "Loaded camera_info from: %s", camera_info_path.c_str());
            } else {
                RCLCPP_WARN(this->get_logger(), "Invalid camera_info URL: %s", url.c_str());
            }
        }

        auto qos = rclcpp::SensorDataQoS();
        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_raw", qos);
        camera_info_pub_ = this->create_publisher<sensor_msgs::msg::CameraInfo>("camera_info", qos);

        cap_.open(video_path);
        if (!cap_.isOpened()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open video: %s", video_path.c_str());
            return;
        }

        int width = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
        int height = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
        int total = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_COUNT));
        double native_fps = cap_.get(cv::CAP_PROP_FPS);
        RCLCPP_INFO(this->get_logger(), "Opened video: %s (%dx%d, %d frames, native_fps=%.1f, publish_fps=%.1f)",
                    video_path.c_str(), width, height, total, native_fps, fps_);

        auto period = std::chrono::duration<double>(1.0 / fps_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(period),
            [this]() { timer_cb(); });
    }

private:
    void timer_cb() {
        cv::Mat frame;
        if (!cap_.read(frame)) {
            if (loop_) {
                cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
                if (!cap_.read(frame)) return;
                RCLCPP_INFO(this->get_logger(), "Video looped");
            } else {
                RCLCPP_INFO(this->get_logger(), "Video ended");
                timer_->cancel();
                return;
            }
        }

        // OpenCV reads BGR, camera_driver publishes rgb8
        cv::Mat rgb;
        cv::cvtColor(frame, rgb, cv::COLOR_BGR2RGB);

        auto stamp = this->now();
        auto image_msg = cv_bridge::CvImage(std_msgs::msg::Header(), "rgb8", rgb).toImageMsg();
        image_msg->header.stamp = stamp;
        image_msg->header.frame_id = "camera_optical_frame";
        image_pub_->publish(*image_msg);

        camera_info_msg_.header.stamp = stamp;
        camera_info_msg_.header.frame_id = "camera_optical_frame";
        camera_info_pub_->publish(camera_info_msg_);
    }

    double fps_{20.0};
    bool loop_{true};
    cv::VideoCapture cap_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VideoPlayerNode>());
    rclcpp::shutdown();
    return 0;
}
