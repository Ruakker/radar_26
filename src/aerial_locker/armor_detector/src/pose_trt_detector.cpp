// Copyright 2026. Licensed under the Apache License, Version 2.0.

#include "armor_detector/pose_trt_detector.hpp"

// std
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <numeric>

// third party
#include <cuda_runtime_api.h>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>

#include <NvInfer.h>

namespace armor_detector {
namespace {
class TrtLogger : public nvinfer1::ILogger {
   public:
    explicit TrtLogger(const rclcpp::Logger &logger) : logger_(logger) {}

    void log(Severity severity, const char *msg) noexcept override {
        switch (severity) {
            case Severity::kINTERNAL_ERROR:
            case Severity::kERROR:
                RCLCPP_ERROR(logger_, "[TensorRT] %s", msg);
                break;
            case Severity::kWARNING:
                RCLCPP_WARN(logger_, "[TensorRT] %s", msg);
                break;
            case Severity::kINFO:
                RCLCPP_INFO(logger_, "[TensorRT] %s", msg);
                break;
            default:
                RCLCPP_DEBUG(logger_, "[TensorRT] %s", msg);
                break;
        }
    }

   private:
    rclcpp::Logger logger_;
};

inline size_t volume(const nvinfer1::Dims &dims) {
    size_t v = 1;
    for (int i = 0; i < dims.nbDims; ++i) {
        v *= static_cast<size_t>(dims.d[i] > 0 ? dims.d[i] : 1);
    }
    return v;
}
}  // namespace

PoseTrtDetector::PoseTrtDetector(const Params &params, const rclcpp::Logger &logger)
    : params_(params), logger_(logger) {
    initialized_ = initEngine();
}

PoseTrtDetector::~PoseTrtDetector() {
    if (context_ != nullptr) {
        delete static_cast<nvinfer1::IExecutionContext *>(context_);
        context_ = nullptr;
    }
    if (engine_ != nullptr) {
        delete static_cast<nvinfer1::ICudaEngine *>(engine_);
        engine_ = nullptr;
    }
    if (runtime_ != nullptr) {
        delete static_cast<nvinfer1::IRuntime *>(runtime_);
        runtime_ = nullptr;
    }
    if (input_device_ != nullptr) {
        cudaFree(input_device_);
        input_device_ = nullptr;
    }
    if (output_device_ != nullptr) {
        cudaFree(output_device_);
        output_device_ = nullptr;
    }
    if (stream_ != nullptr) {
        cudaStreamDestroy(static_cast<cudaStream_t>(stream_));
        stream_ = nullptr;
    }
}

bool PoseTrtDetector::isInitialized() const noexcept { return initialized_; }

bool PoseTrtDetector::initEngine() {
    // NOTE: must be static — the TensorRT runtime/engine hold a pointer to the logger,
    // so it has to outlive them (a stack local would dangle after this function returns).
    static TrtLogger trt_logger(logger_);
    std::ifstream engine_file(params_.engine_path, std::ios::binary);
    if (!engine_file.is_open()) {
        RCLCPP_ERROR(logger_, "Failed to open TensorRT engine: %s", params_.engine_path.c_str());
        return false;
    }
    engine_file.seekg(0, std::ios::end);
    size_t size = static_cast<size_t>(engine_file.tellg());
    engine_file.seekg(0, std::ios::beg);
    std::vector<char> engine_data(size);
    engine_file.read(engine_data.data(), static_cast<std::streamsize>(size));
    engine_file.close();

    // Ultralytics YOLO export prepends JSON metadata before the TRT engine data.
    // Search for the TRT magic tag "ftrt" (0x66747274) and skip the metadata prefix.
    constexpr uint32_t kTRT_MAGIC = 0x74727466;  // "ftrt" in little-endian
    const char *data_ptr = engine_data.data();
    size_t trt_size = size;
    for (size_t offset = 0; offset + sizeof(uint32_t) <= size; ++offset) {
        uint32_t magic;
        std::memcpy(&magic, data_ptr + offset, sizeof(uint32_t));
        if (magic == kTRT_MAGIC) {
            data_ptr += offset;
            trt_size = size - offset;
            RCLCPP_INFO(logger_, "TRT magic found at offset %zu, engine size %zu", offset, trt_size);
            break;
        }
    }

    runtime_ = nvinfer1::createInferRuntime(trt_logger);
    if (runtime_ == nullptr) {
        RCLCPP_ERROR(logger_, "Failed to create TensorRT runtime");
        return false;
    }

    engine_ = static_cast<nvinfer1::IRuntime *>(runtime_)->deserializeCudaEngine(
        data_ptr, trt_size);
    if (engine_ == nullptr) {
        RCLCPP_ERROR(logger_, "Failed to deserialize TensorRT engine");
        return false;
    }

    context_ = static_cast<nvinfer1::ICudaEngine *>(engine_)->createExecutionContext();
    if (context_ == nullptr) {
        RCLCPP_ERROR(logger_, "Failed to create TensorRT execution context");
        return false;
    }

    auto *engine = static_cast<nvinfer1::ICudaEngine *>(engine_);
    auto *context = static_cast<nvinfer1::IExecutionContext *>(context_);

    int nb_io = engine->getNbIOTensors();
    for (int i = 0; i < nb_io; ++i) {
        const char *name = engine->getIOTensorName(i);
        if (engine->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT) {
            input_name_ = name;
        } else {
            output_name_ = name;
        }
    }

    if (input_name_.empty() || output_name_.empty()) {
        RCLCPP_ERROR(logger_, "Failed to find input/output tensors in TensorRT engine");
        return false;
    }

    nvinfer1::Dims input_dims = engine->getTensorShape(input_name_.c_str());
    if (input_dims.nbDims == 4) {
        if (input_dims.d[2] == -1 || input_dims.d[3] == -1) {
            input_dims.d[2] = params_.input_height;
            input_dims.d[3] = params_.input_width;
            context->setInputShape(input_name_.c_str(), input_dims);
        } else {
            params_.input_height = input_dims.d[2];
            params_.input_width = input_dims.d[3];
        }
    }

    input_bytes_ = volume(context->getTensorShape(input_name_.c_str())) * sizeof(float);
    output_bytes_ = volume(context->getTensorShape(output_name_.c_str())) * sizeof(float);

    if (cudaStreamCreate(reinterpret_cast<cudaStream_t *>(&stream_)) != cudaSuccess) {
        RCLCPP_ERROR(logger_, "Failed to create CUDA stream");
        return false;
    }

    if (cudaMalloc(&input_device_, input_bytes_) != cudaSuccess) {
        RCLCPP_ERROR(logger_, "Failed to allocate input device memory");
        return false;
    }
    if (cudaMalloc(&output_device_, output_bytes_) != cudaSuccess) {
        RCLCPP_ERROR(logger_, "Failed to allocate output device memory");
        return false;
    }

    return true;
}

cv::Mat PoseTrtDetector::letterbox(const cv::Mat &img, int new_w, int new_h,
                                   LetterboxInfo &info) const {
    int orig_w = img.cols;
    int orig_h = img.rows;
    float r = std::min(static_cast<float>(new_w) / orig_w, static_cast<float>(new_h) / orig_h);
    int resized_w = static_cast<int>(std::round(orig_w * r));
    int resized_h = static_cast<int>(std::round(orig_h * r));
    info.scale = r;
    int pad_w = new_w - resized_w;
    int pad_h = new_h - resized_h;
    info.pad_w = pad_w / 2;
    info.pad_h = pad_h / 2;

    cv::Mat resized;
    cv::resize(img, resized, cv::Size(resized_w, resized_h));

    cv::Mat padded(new_h, new_w, img.type(), cv::Scalar(114, 114, 114));
    resized.copyTo(padded(cv::Rect(info.pad_w, info.pad_h, resized_w, resized_h)));
    return padded;
}

std::vector<PoseDetection> PoseTrtDetector::infer(const cv::Mat &bgr_img) {
    std::vector<PoseDetection> empty;
    if (!initialized_) {
        return empty;
    }

    if (bgr_img.empty()) {
        return empty;
    }

    auto *context = static_cast<nvinfer1::IExecutionContext *>(context_);

    LetterboxInfo lb_info;
    cv::Mat input_img;
    if (params_.letterbox) {
        input_img = letterbox(bgr_img, params_.input_width, params_.input_height, lb_info);
    } else {
        cv::resize(bgr_img, input_img, cv::Size(params_.input_width, params_.input_height));
    }

    if (params_.input_rgb) {
        cv::cvtColor(input_img, input_img, cv::COLOR_BGR2RGB);
    }

    input_img.convertTo(input_img, CV_32F, 1.0 / 255.0);

    int chw = params_.input_width * params_.input_height;
    std::vector<float> input_data(3 * chw);
    std::vector<cv::Mat> channels(3);
    for (int i = 0; i < 3; ++i) {
        channels[i] = cv::Mat(params_.input_height, params_.input_width, CV_32F,
                              input_data.data() + i * chw);
    }
    cv::split(input_img, channels);

    if (cudaMemcpyAsync(input_device_, input_data.data(), input_bytes_, cudaMemcpyHostToDevice,
                        static_cast<cudaStream_t>(stream_)) != cudaSuccess) {
        RCLCPP_ERROR(logger_, "Failed to copy input to device");
        return empty;
    }

    context->setTensorAddress(input_name_.c_str(), input_device_);
    context->setTensorAddress(output_name_.c_str(), output_device_);

    if (!context->enqueueV3(static_cast<cudaStream_t>(stream_))) {
        RCLCPP_ERROR(logger_, "TensorRT enqueue failed");
        return empty;
    }

    std::vector<float> output_data(output_bytes_ / sizeof(float));
    if (cudaMemcpyAsync(output_data.data(), output_device_, output_bytes_, cudaMemcpyDeviceToHost,
                        static_cast<cudaStream_t>(stream_)) != cudaSuccess) {
        RCLCPP_ERROR(logger_, "Failed to copy output to host");
        return empty;
    }

    cudaStreamSynchronize(static_cast<cudaStream_t>(stream_));

    nvinfer1::Dims out_dims = context->getTensorShape(output_name_.c_str());
    std::vector<int> dims(out_dims.d, out_dims.d + out_dims.nbDims);

    return decodeDetections(output_data, dims, lb_info, bgr_img.cols, bgr_img.rows);
}

std::vector<PoseDetection> PoseTrtDetector::decodeDetections(const std::vector<float> &output,
                                                             const std::vector<int> &dims,
                                                             const LetterboxInfo &info,
                                                             int orig_w,
                                                             int orig_h) const {
    std::vector<PoseDetection> dets;
    if (output.empty()) {
        return dets;
    }

    // 从 dims 推断每检测的值数: [batch, max_det, vals_per_det] 或 [max_det, vals_per_det]
    int nb_dims = static_cast<int>(dims.size());
    int n_vals = 0;
    for (int d = 0; d < nb_dims; ++d) {
        if (dims[d] > 4) {  // 跳过 batch=1 和 max_det=300，取 vals_per_det
            n_vals = dims[d];
        }
    }
    if (n_vals < 6) {
        RCLCPP_WARN(logger_, "Unexpected output dims, n_vals=%d", n_vals);
        return dets;
    }

    // 输出格式:
    //   8 值: [x1,y1,x2,y2,conf,cls,kp_x,kp_y]          — kpt_shape=[1,2] (1个关键点, 2D)
    //   9 值: [cx,cy,w,h,conf,cls,kp_x,kp_y,kp_conf]     — kpt_shape=[1,3] (1个关键点, 3D)
    //  57+ 值: [x1,y1,x2,y2,conf,cls,kp0..kpN]           — kpt_shape=[17,3] (17个关键点, 3D)
    // 8值格式下bbox是角点格式([x1,y1,x2,y2])，9值格式下是中心格式([cx,cy,w,h])
    bool kp_has_conf = (n_vals >= 9);  // >=9 才有关键点置信度
    bool bbox_is_corner = (n_vals != 9);  // 9值格式是cxcywh，其他格式是xyxy

    RCLCPP_INFO_ONCE(logger_, "Pose decode: n_vals=%d, kp_has_conf=%d, bbox_corner=%d",
                     n_vals, kp_has_conf, bbox_is_corner);

    // 逆 letterbox: 点到原图
    auto to_image_point = [&](float px, float py) -> cv::Point2f {
        if (params_.letterbox) {
            px = (px - info.pad_w) / info.scale;
            py = (py - info.pad_h) / info.scale;
        } else {
            float sx = static_cast<float>(orig_w) / params_.input_width;
            float sy = static_cast<float>(orig_h) / params_.input_height;
            px *= sx;
            py *= sy;
        }
        return cv::Point2f(
            std::clamp(px, 0.0F, static_cast<float>(orig_w - 1)),
            std::clamp(py, 0.0F, static_cast<float>(orig_h - 1)));
    };

    // 逆 letterbox: 矩形到原图
    auto to_image_rect = [&](float x1, float y1, float x2, float y2) {
        cv::Rect2f rect(x1, y1, x2 - x1, y2 - y1);
        if (params_.letterbox) {
            rect.x = (rect.x - info.pad_w) / info.scale;
            rect.y = (rect.y - info.pad_h) / info.scale;
            rect.width /= info.scale;
            rect.height /= info.scale;
        } else {
            float sx = static_cast<float>(orig_w) / params_.input_width;
            float sy = static_cast<float>(orig_h) / params_.input_height;
            rect.x *= sx;
            rect.y *= sy;
            rect.width *= sx;
            rect.height *= sy;
        }
        rect.x = std::max(0.0F, rect.x);
        rect.y = std::max(0.0F, rect.y);
        rect.width = std::max(0.0F, std::min(rect.width, static_cast<float>(orig_w) - rect.x));
        rect.height = std::max(0.0F, std::min(rect.height, static_cast<float>(orig_h) - rect.y));
        return rect;
    };

    // 确定布局: [batch, max_det, vals] or [max_det, vals]
    int rows = 0;
    bool col_major = false;
    if (nb_dims == 3) {
        rows = (dims[2] == n_vals) ? dims[1] : (dims[1] == n_vals ? dims[2] : 0);
        col_major = (dims[1] == n_vals);
    } else if (nb_dims == 2) {
        rows = (dims[1] == n_vals) ? dims[0] : (dims[0] == n_vals ? dims[1] : 0);
        col_major = (dims[0] == n_vals);
    } else if (nb_dims == 1) {
        rows = static_cast<int>(output.size() / n_vals);
    }

    if (rows <= 0) {
        RCLCPP_WARN(logger_, "Unexpected output dims for TensorRT pose detector");
        return dets;
    }

    auto get_val = [&](int row, int col) -> float {
        return col_major ? output[col * rows + row] : output[row * n_vals + col];
    };

    for (int i = 0; i < rows; ++i) {
        float conf = get_val(i, 4);  // col 4 = confidence
        if (conf < params_.conf_thres) continue;

        PoseDetection det;
        det.score = conf;
        det.class_id = static_cast<int>(std::round(get_val(i, 5)));

        if (bbox_is_corner) {
            // [x1, y1, x2, y2]
            det.bbox = to_image_rect(get_val(i, 0), get_val(i, 1),
                                     get_val(i, 2), get_val(i, 3));
        } else {
            // [cx, cy, w, h] — 仅 9 值格式
            float cx = get_val(i, 0), cy = get_val(i, 1);
            float w = get_val(i, 2), h = get_val(i, 3);
            det.bbox = to_image_rect(cx - w * 0.5F, cy - h * 0.5F,
                                     cx + w * 0.5F, cy + h * 0.5F);
        }

        // 关键点从 col 6 开始
        det.center = to_image_point(get_val(i, 6), get_val(i, 7));

        // 关键点置信度（部分格式没有）
        det.kp_conf = kp_has_conf ? get_val(i, 8) : conf;

        dets.push_back(det);
    }

    std::sort(dets.begin(), dets.end(), [](const PoseDetection &a, const PoseDetection &b) {
        return a.score > b.score;
    });

    if (params_.max_det > 0 && static_cast<int>(dets.size()) > params_.max_det) {
        dets.resize(params_.max_det);
    }

    return dets;
}

}  // namespace armor_detector
