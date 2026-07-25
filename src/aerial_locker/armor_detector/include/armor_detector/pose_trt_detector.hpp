// Copyright 2026. Licensed under the Apache License, Version 2.0.
//
// TensorRT based detector for YOLO-pose keypoint detection.
// The model output keypoints directly represent the target center coordinates.

#ifndef ARMOR_DETECTOR_POSE_TRT_DETECTOR_HPP_
#define ARMOR_DETECTOR_POSE_TRT_DETECTOR_HPP_

// std
#include <memory>
#include <string>
#include <vector>
// third party
#include <cuda_runtime_api.h>
#include <opencv2/core.hpp>
#include <rclcpp/logger.hpp>

namespace armor_detector {

struct PoseDetection {
    cv::Point2f center;   // keypoint in original image coordinates (target center)
    cv::Rect2f bbox;      // bounding box in original coordinates (for debug viz)
    float score;          // detection confidence
    float kp_conf;        // keypoint confidence
    int class_id;         // 0: grey, 1: colored (red/blue/purple)
};

class PoseTrtDetector {
   public:
    struct Params {
        std::string engine_path;
        int input_width = 640;
        int input_height = 640;
        float conf_thres = 0.25f;
        int max_det = 1;
        bool input_rgb = true;
        bool letterbox = true;
    };

    PoseTrtDetector(const Params &params, const rclcpp::Logger &logger);
    ~PoseTrtDetector();

    bool isInitialized() const noexcept;

    std::vector<PoseDetection> infer(const cv::Mat &bgr_img);

   private:
    struct LetterboxInfo {
        float scale = 1.0f;
        int pad_w = 0;
        int pad_h = 0;
    };

    std::vector<PoseDetection> decodeDetections(const std::vector<float> &output,
                                                const std::vector<int> &dims,
                                                const LetterboxInfo &info,
                                                int orig_w,
                                                int orig_h) const;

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

    // GPU buffer for raw source BGR image (uploaded per-frame, then kernel reads from it)
    void *input_src_device_{nullptr};
    size_t input_src_bytes_{0};

    // TensorRT objects (opaque pointers to avoid exposing headers in the header file)
    void *runtime_{nullptr};
    void *engine_{nullptr};
    void *context_{nullptr};
};

// Fused CUDA preprocessing kernel launcher (implemented in pose_trt_preprocess.cu)
cudaError_t launchPreprocessKernel(const uint8_t *src_dev, float *dst_dev, int src_w, int src_h,
                                    int src_step, int dst_w, int dst_h, float scale, int pad_w,
                                    int pad_h, bool input_rgb, cudaStream_t stream);

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR_POSE_TRT_DETECTOR_HPP_
