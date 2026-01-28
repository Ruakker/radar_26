// Copyright 2026. Licensed under the Apache License, Version 2.0.
//
// TensorRT based detector for armor ROI pre-detection.

#ifndef ARMOR_DETECTOR_ARMOR_TRT_DETECTOR_HPP_
#define ARMOR_DETECTOR_ARMOR_TRT_DETECTOR_HPP_

// std
#include <memory>
#include <string>
#include <vector>
// third party
#include <opencv2/core.hpp>
#include <rclcpp/logger.hpp>

namespace armor_detector {

struct TrtDetection {
    cv::Rect2f bbox;
    float score;
    int class_id;
};

class ArmorTrtDetector {
   public:
    struct Params {
        std::string engine_path;
        int input_width = 640;
        int input_height = 640;
        int num_classes = 3;
        float conf_thres = 0.25f;
        float iou_thres = 0.45f;
        int max_det = 100;
        bool input_rgb = true;
        bool letterbox = true;
        std::string bbox_format = "xywh";  // "xywh" or "xyxy"
        bool output_normalized = false;
        float roi_padding = 0.1f;
    };

    ArmorTrtDetector(const Params &params, const rclcpp::Logger &logger);
    ~ArmorTrtDetector();

    bool isInitialized() const noexcept;

    std::vector<TrtDetection> infer(const cv::Mat &bgr_img);

   private:
    struct LetterboxInfo {
        float scale = 1.0f;
        int pad_w = 0;
        int pad_h = 0;
    };

    cv::Mat letterbox(const cv::Mat &img, int new_w, int new_h, LetterboxInfo &info) const;

    std::vector<TrtDetection> decodeDetections(const std::vector<float> &output,
                                               const std::vector<int> &dims,
                                               const LetterboxInfo &info,
                                               int orig_w,
                                               int orig_h) const;

    static float iou(const cv::Rect2f &a, const cv::Rect2f &b);
    std::vector<TrtDetection> nms(const std::vector<TrtDetection> &dets) const;

    bool initEngine();

    Params params_{};
    rclcpp::Logger logger_;
    bool initialized_{false};

    void *input_device_{nullptr};
    void *output_device_{nullptr};
    size_t input_bytes_{0};
    size_t output_bytes_{0};

    std::string input_name_;
    std::string output_name_;

    void *stream_{nullptr};

    // TensorRT objects (opaque pointers to avoid exposing headers in the header file)
    void *runtime_{nullptr};
    void *engine_{nullptr};
    void *context_{nullptr};
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR_ARMOR_TRT_DETECTOR_HPP_
