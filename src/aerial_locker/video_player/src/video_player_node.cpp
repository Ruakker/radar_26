#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <algorithm>

using namespace std::chrono_literals;

static const std::vector<double> SPEED_OPTIONS = {
    0.125, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 4.0, 8.0
};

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

        base_fps_ = fps;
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
        total_frames_ = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_COUNT));
        double native_fps = cap_.get(cv::CAP_PROP_FPS);
        RCLCPP_INFO(this->get_logger(), "Opened video: %s (%dx%d, %d frames, native_fps=%.1f, base_fps=%.1f)",
                    video_path.c_str(), width, height, total_frames_, native_fps, base_fps_);

        printHelp();

        // Start keyboard input thread
        enableRawMode();
        keyboard_thread_ = std::thread(&VideoPlayerNode::keyboardLoop, this);

        // Schedule a fixed fast timer (60Hz) — actual frame rate is
        // controlled by time-throttling inside the callback.
        timer_ = this->create_wall_timer(16ms, [this]() { timer_cb(); });
        last_publish_time_ = this->now();
    }

    ~VideoPlayerNode() override {
        running_ = false;
        if (keyboard_thread_.joinable()) {
            keyboard_thread_.join();
        }
        disableRawMode();
    }

private:
    void printHelp() {
        std::string help = R"(
╔══════════════════════════════════════════════════════════╗
║           Video Player Keyboard Controls                ║
╠══════════════════════════════════════════════════════════╣
║  SPACE        Pause / Resume                           ║
║  ↑ (Up)       Speed up                                 ║
║  ↓ (Down)     Slow down                                ║
║  E            Step forward  1 frame (when paused)      ║
║  Q            Step backward 1 frame (when paused)       ║
║  R            Reset speed to 1.0x                      ║
║  H            Show this help                           ║
╚══════════════════════════════════════════════════════════╝
)";
        RCLCPP_INFO(this->get_logger(), "%s", help.c_str());
    }

    // ─── Terminal raw mode ────────────────────────────────────
    void enableRawMode() {
        tty_fd_ = open("/dev/tty", O_RDONLY | O_NONBLOCK);
        if (tty_fd_ < 0) {
            RCLCPP_WARN(this->get_logger(), "Cannot open /dev/tty, falling back to stdin");
            tty_fd_ = STDIN_FILENO;
        }
        tcgetattr(tty_fd_, &orig_termios_);
        struct termios raw = orig_termios_;
        raw.c_lflag &= ~(ECHO | ICANON);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 1;  // 100ms read timeout
        tcsetattr(tty_fd_, TCSAFLUSH, &raw);
    }

    void disableRawMode() {
        tcsetattr(tty_fd_, TCSAFLUSH, &orig_termios_);
        if (tty_fd_ != STDIN_FILENO) {
            close(tty_fd_);
        }
    }

    // ─── Keyboard input thread ───────────────────────────────
    void keyboardLoop() {
        while (running_) {
            char c;
            int n = read(tty_fd_, &c, 1);
            if (n <= 0) {
                std::this_thread::sleep_for(10ms);
                continue;
            }

            if (c == ' ') {
                // Toggle pause
                togglePause();
            } else if (c == '\033') {
                // Escape sequence (arrow keys)
                char seq[2];
                if (read(tty_fd_, &seq[0], 1) <= 0) continue;
                if (read(tty_fd_, &seq[1], 1) <= 0) continue;
                if (seq[0] == '[') {
                    if (seq[1] == 'A') {
                        adjustSpeed(true);   // Up: faster
                    } else if (seq[1] == 'B') {
                        adjustSpeed(false);  // Down: slower
                    }
                }
            } else if (c == 'e' || c == 'E') {
                stepFrame(true);   // step forward
            } else if (c == 'q' || c == 'Q') {
                stepFrame(false);  // step backward
            } else if (c == 'r' || c == 'R') {
                resetSpeed();
            } else if (c == 'h' || c == 'H') {
                printHelp();
            }
        }
    }

    // ─── Actions (called from keyboard thread) ────────────────
    void togglePause() {
        bool was_paused = paused_.exchange(!paused_);
        if (!was_paused) {
            RCLCPP_INFO(this->get_logger(), "⏸  PAUSED");
        } else {
            RCLCPP_INFO(this->get_logger(), "▶  RESUMED (speed: %.2fx)", speed_.load());
        }
    }

    void adjustSpeed(bool faster) {
        double current = speed_.load();
        int current_idx = -1;
        double min_diff = 1e9;
        for (size_t i = 0; i < SPEED_OPTIONS.size(); ++i) {
            double diff = std::abs(SPEED_OPTIONS[i] - current);
            if (diff < min_diff) {
                min_diff = diff;
                current_idx = static_cast<int>(i);
            }
        }

        int new_idx = current_idx;
        if (faster) {
            new_idx = std::min(current_idx + 1, static_cast<int>(SPEED_OPTIONS.size()) - 1);
        } else {
            new_idx = std::max(current_idx - 1, 0);
        }

        if (new_idx != current_idx) {
            speed_.store(SPEED_OPTIONS[new_idx]);
            RCLCPP_INFO(this->get_logger(), "⏩ Speed: %.2fx", SPEED_OPTIONS[new_idx]);
        }
    }

    void resetSpeed() {
        speed_.store(1.0);
        RCLCPP_INFO(this->get_logger(), "⏩ Speed reset to 1.00x");
    }

    void stepFrame(bool forward) {
        if (forward) {
            int pending = pending_steps_.fetch_add(1);
            RCLCPP_INFO(this->get_logger(), "Step forward  (pending: %d)", pending + 1);
        } else {
            int pending = pending_steps_.fetch_sub(1);
            RCLCPP_INFO(this->get_logger(), "Step backward (pending: %d)", pending - 1);
        }
    }

    // ─── Timer callback (fixed 60Hz polling) ──────────────────
    void timer_cb() {
        bool is_paused = paused_.load();

        // Always handle frame stepping (works whether paused or not)
        int steps = pending_steps_.exchange(0);
        while (steps > 0) {
            stepForward();
            last_publish_time_ = this->now();
            --steps;
        }
        while (steps < 0) {
            stepBackward();
            last_publish_time_ = this->now();
            ++steps;
        }

        if (is_paused) {
            return;  // paused: only step, no auto-advance
        }

        // Normal playback: time-throttled by current speed
        double interval = 1.0 / (base_fps_ * speed_.load());
        auto elapsed = (this->now() - last_publish_time_).seconds();
        if (elapsed >= interval) {
            publishNextFrame();
            last_publish_time_ = this->now();
        }
    }

    void publishNextFrame() {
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
        publishFrame(frame);
    }

    void stepForward() {
        publishNextFrame();
    }

    void stepBackward() {
        // Get current position (0-based index of next frame to read)
        int current_pos = static_cast<int>(cap_.get(cv::CAP_PROP_POS_FRAMES));
        // To go back one frame, seek to current-2 and read one frame
        // (leaves us at current-1 which is the frame we want)
        int seek_pos = std::max(current_pos - 2, 0);
        cap_.set(cv::CAP_PROP_POS_FRAMES, seek_pos);
        // Read and discard if we just needed to seek, but we actually want the next frame
        // Actually: after seek to current-2, reading gives us frame current-1
        // But if we only want to go back 1 frame from where we are after reading frame current-1...
        //
        // After a normal read of frame N, CAP_PROP_POS_FRAMES ≈ N+1
        // To go back to frame N-1: seek to N-2, read → get frame N-1, position becomes ≈ N
        // This is correct.
        cv::Mat frame;
        if (cap_.read(frame)) {
            publishFrame(frame);
        } else {
            // Seek failed, try from start
            if (seek_pos > 0) {
                cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
                if (cap_.read(frame)) {
                    publishFrame(frame);
                }
            }
        }
    }

    void publishFrame(const cv::Mat& frame) {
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

    // ─── State ─────────────────────────────────────────────────
    double base_fps_{20.0};
    bool loop_{true};
    int total_frames_{0};

    // Thread-safe state
    std::atomic<bool> running_{true};
    std::atomic<bool> paused_{false};
    std::atomic<double> speed_{1.0};
    std::atomic<int> pending_steps_{0};  // >0: forward steps, <0: backward steps

    // Only touched in timer callback
    rclcpp::Time last_publish_time_{0};

    // Resources
    cv::VideoCapture cap_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // Terminal & keyboard
    int tty_fd_{STDIN_FILENO};
    struct termios orig_termios_;
    std::thread keyboard_thread_;
};

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VideoPlayerNode>());
    rclcpp::shutdown();
    return 0;
}
