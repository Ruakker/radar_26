#ifndef TIME_H
#define TIME_H

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <rclcpp/clock.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

#include "utils/circlequeue.h"

class TimeSync {
   public:
    double time_init_;  // 初始化时间（视觉时间）
    double time_gap_;   // MCU时间与视觉时间之间的差值

    TimeSync(double time_init = 0.0, double time_gap = 0.0,
             rclcpp::Clock::SharedPtr clock = nullptr)
        : time_init_(time_init),
          time_gap_(time_gap),
          newest_time_gap_filter_(0),
          last_recording_time_(0),
          time_gap_queue_(),
          clock_(clock) {}

    // 获取当前视觉时间（从初始化时间开始的毫秒数）
    double getNowVisualTime() const {
        if (!clock_) {
            return 0.0;
        }
        auto time_tmp = clock_->now();
        double time_temp_ms = time_tmp.nanoseconds() / 1e6;  // 纳秒转毫秒
        return time_temp_ms - time_init_;
    }

    // 获取当前MCU时间
    double getNowMCUTime() const { return getNowVisualTime() + time_gap_; }

    // MCU时间和视觉时间之间的转换
    // type: 1 = MCU时间转视觉时间, 0 = 视觉时间转MCU时间
    double convertTimeBetweenMCUAndVisual(double time, bool type) const {
        if (type == 1) {
            return time + time_gap_;  // MCU -> Visual
        } else if (type == 0) {
            return time - time_gap_;  // Visual -> MCU
        }
        return time;
    }

    // Linux系统时间转视觉时间
    double linuxTimeToVisualTime(double linux_time) const { return linux_time - time_init_; }

    // 填充姿态MCU时间（处理时间回绕）
    double fillPoseVisualTime(int64_t pose_mcu_time_unfilled) const {
        int64_t current_mcu_time = static_cast<int64_t>(getNowMCUTime());
        int64_t temp = (current_mcu_time / 1000) * 1000 + pose_mcu_time_unfilled;
        int64_t delta_time = temp - current_mcu_time;
        int64_t full_pose_mcu_time = 0;

        if (delta_time > 400) {
            full_pose_mcu_time = temp - 800;
        } else if (delta_time < -400) {
            full_pose_mcu_time = temp + 800;
        } else {
            full_pose_mcu_time = temp;
        }

        double full_pose_visual_time = full_pose_mcu_time - time_gap_;
        return full_pose_visual_time;
    }

    // 判断是否到达记录时间间隔（约100ms）
    bool judgeTimeInterval() {
        double current_visual_time = getNowVisualTime();
        bool timer_case = false;

        if (std::abs(current_visual_time - last_recording_time_) < 105 &&
            std::abs(current_visual_time - last_recording_time_) > 95) {
            timer_case = true;
        }

        last_recording_time_ = current_visual_time;
        return timer_case;
    }

    // 计算并更新时间偏差
    void updateTimeGap(int64_t base_mcu_time) {
        double current_visual_time = getNowVisualTime();
        int64_t time_gap = base_mcu_time - static_cast<int64_t>(current_visual_time);

        time_gap_queue_.push(time_gap);

        // 计算平均时间偏差
        int64_t average_time_gap = 0;
        for (int i = time_gap_queue_.head; i != time_gap_queue_.tail;
             i = (i + 1) % time_gap_queue_.size) {
            average_time_gap += time_gap_queue_.values[i];
        }

        if (time_gap_queue_.length > 0) {
            average_time_gap = average_time_gap / time_gap_queue_.length;
        }

        newest_time_gap_filter_ = average_time_gap;
        time_gap_ = static_cast<double>(newest_time_gap_filter_);
    }

    // Getter方法
    double getTimeInit() const { return time_init_; }
    double getTimeGap() const { return time_gap_; }
    int64_t getNewestTimeGapFilter() const { return newest_time_gap_filter_; }
    double getLastRecordingTime() const { return last_recording_time_; }

    // Setter方法
    void setTimeInit(double time_init) { time_init_ = time_init; }
    void setTimeGap(double time_gap) { time_gap_ = time_gap; }
    void setClock(rclcpp::Clock::SharedPtr clock) { clock_ = clock; }

   private:
    int64_t newest_time_gap_filter_;          // 最新时间偏差滤波值
    double last_recording_time_;              // 上次记录时间
    CircleQueue<double, 10> time_gap_queue_;  // 时间偏差队列
    rclcpp::Clock::SharedPtr clock_;          // ROS时钟
};

#endif  // TIME_H