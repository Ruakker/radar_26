// Copyright 2026. Licensed under the Apache License, Version 2.0.

#include "armor_detector/armor_trt_detector.hpp"

// std
#include <algorithm>
#include <cmath>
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

ArmorTrtDetector::ArmorTrtDetector(const Params &params, const rclcpp::Logger &logger)
    : params_(params), logger_(logger) {
    initialized_ = initEngine();
}

ArmorTrtDetector::~ArmorTrtDetector() {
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

bool ArmorTrtDetector::isInitialized() const noexcept { return initialized_; }

bool ArmorTrtDetector::initEngine() {
    TrtLogger trt_logger(logger_);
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

    runtime_ = nvinfer1::createInferRuntime(trt_logger);
    if (runtime_ == nullptr) {
        RCLCPP_ERROR(logger_, "Failed to create TensorRT runtime");
        return false;
    }

    engine_ = static_cast<nvinfer1::IRuntime *>(runtime_)->deserializeCudaEngine(
        engine_data.data(), size);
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

cv::Mat ArmorTrtDetector::letterbox(const cv::Mat &img, int new_w, int new_h,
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

std::vector<TrtDetection> ArmorTrtDetector::infer(const cv::Mat &bgr_img) {
    std::vector<TrtDetection> empty;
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

    auto dets = decodeDetections(output_data, dims, lb_info, bgr_img.cols, bgr_img.rows);
    return nms(dets);
}

std::vector<TrtDetection> ArmorTrtDetector::decodeDetections(const std::vector<float> &output,
                                                             const std::vector<int> &dims,
                                                             const LetterboxInfo &info,
                                                             int orig_w,
                                                             int orig_h) const {
    std::vector<TrtDetection> dets;
    if (output.empty()) {
        return dets;
    }

    int nb_dims = static_cast<int>(dims.size());
    int rows = 0;
    bool col_major = false;
    if (nb_dims == 3) {
        if (dims[2] == 6) {
            rows = dims[1];
        } else if (dims[1] == 6) {
            rows = dims[2];
            col_major = true;
        }
    } else if (nb_dims == 2) {
        if (dims[1] == 6) {
            rows = dims[0];
        } else if (dims[0] == 6) {
            rows = dims[1];
            col_major = true;
        }
    } else if (nb_dims == 1) {
        rows = static_cast<int>(output.size() / 6);
    }

    if (rows <= 0) {
        RCLCPP_WARN(logger_, "Unexpected output dims for TensorRT detector");
        return dets;
    }

    auto get_val = [&](int row, int col) -> float {
        if (!col_major) {
            return output[row * 6 + col];
        }
        return output[col * rows + row];
    };

    for (int i = 0; i < rows; ++i) {
        float x = get_val(i, 0);
        float y = get_val(i, 1);
        float w = get_val(i, 2);
        float h = get_val(i, 3);
        float conf = get_val(i, 4);
        float cls = get_val(i, 5);
        if (conf < params_.conf_thres) {
            continue;
        }

        if (params_.output_normalized) {
            x *= static_cast<float>(params_.input_width);
            y *= static_cast<float>(params_.input_height);
            w *= static_cast<float>(params_.input_width);
            h *= static_cast<float>(params_.input_height);
        }

        cv::Rect2f rect;
        if (params_.bbox_format == "xyxy") {
            rect = cv::Rect2f(cv::Point2f(x, y), cv::Point2f(w, h));
        } else {
            rect = cv::Rect2f(x - w / 2.0F, y - h / 2.0F, w, h);
        }

        if (params_.letterbox) {
            rect.x = (rect.x - info.pad_w) / info.scale;
            rect.y = (rect.y - info.pad_h) / info.scale;
            rect.width = rect.width / info.scale;
            rect.height = rect.height / info.scale;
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
        rect.width = std::min(rect.width, static_cast<float>(orig_w) - rect.x);
        rect.height = std::min(rect.height, static_cast<float>(orig_h) - rect.y);

        TrtDetection det;
        det.bbox = rect;
        det.score = conf;
        det.class_id = static_cast<int>(std::round(cls));
        if (det.class_id < 0 || det.class_id >= params_.num_classes) {
            continue;
        }
        dets.push_back(det);
    }

    std::sort(dets.begin(), dets.end(), [](const TrtDetection &a, const TrtDetection &b) {
        return a.score > b.score;
    });

    if (params_.max_det > 0 && static_cast<int>(dets.size()) > params_.max_det) {
        dets.resize(params_.max_det);
    }

    return dets;
}

float ArmorTrtDetector::iou(const cv::Rect2f &a, const cv::Rect2f &b) {
    float inter_x1 = std::max(a.x, b.x);
    float inter_y1 = std::max(a.y, b.y);
    float inter_x2 = std::min(a.x + a.width, b.x + b.width);
    float inter_y2 = std::min(a.y + a.height, b.y + b.height);
    float inter_w = std::max(0.0F, inter_x2 - inter_x1);
    float inter_h = std::max(0.0F, inter_y2 - inter_y1);
    float inter_area = inter_w * inter_h;
    float union_area = a.area() + b.area() - inter_area;
    if (union_area <= 0.0F) {
        return 0.0F;
    }
    return inter_area / union_area;
}

std::vector<TrtDetection> ArmorTrtDetector::nms(const std::vector<TrtDetection> &dets) const {
    std::vector<TrtDetection> result;
    std::vector<bool> suppressed(dets.size(), false);

    for (size_t i = 0; i < dets.size(); ++i) {
        if (suppressed[i]) {
            continue;
        }
        result.push_back(dets[i]);
        for (size_t j = i + 1; j < dets.size(); ++j) {
            if (suppressed[j]) {
                continue;
            }
            if (dets[i].class_id != dets[j].class_id) {
                continue;
            }
            if (iou(dets[i].bbox, dets[j].bbox) > params_.iou_thres) {
                suppressed[j] = true;
            }
        }
    }

    if (params_.max_det > 0 && static_cast<int>(result.size()) > params_.max_det) {
        result.resize(params_.max_det);
    }

    return result;
}

}  // namespace armor_detector
