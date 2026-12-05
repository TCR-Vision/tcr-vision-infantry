#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <openvino/openvino.hpp>

#include "buff_algo/detector/detector_common.hpp"

namespace buff_algo {

// 浙大模型的 OpenVINO 推理与解码器（ONNX / OpenVINO IR）。
// 要求模型输入 [1, 3, 384, 640]、输出 [1, 5040, 26]。
class BuffDetector {
public:
    explicit BuffDetector(
        const std::string& model_path,
        BuffDetectorConfig config = {}
    );

    ~BuffDetector();

    std::vector<BuffDetection> detect(const cv::Mat& bgr_image);

    // 额外返回模型原始关键点，供可视化使用。
    std::vector<DetectedBuff> detect_with_keypoints(const cv::Mat& bgr_image);

    cv::Size input_size() const { return input_size_; }

private:
    ov::Core core_;
    ov::CompiledModel model_;
    ov::InferRequest request_;

    BuffDetectorConfig config_;
    cv::Size input_size_{640, 384};
};

} // namespace buff_algo
