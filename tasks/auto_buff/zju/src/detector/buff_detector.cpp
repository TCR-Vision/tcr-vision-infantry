#include "buff_algo/detector/buff_detector.hpp"

#include <algorithm>
#include <stdexcept>
#include <opencv2/dnn.hpp>

namespace buff_algo {
BuffDetector::BuffDetector(const std::string& model_path, BuffDetectorConfig config)
    : config_(config) {
    model_ = core_.compile_model(core_.read_model(model_path), "CPU");
    if (model_.inputs().size() != 1 || model_.outputs().size() != 1 ||
        model_.input().get_shape() != ov::Shape{1, 3, 384, 640} ||
        model_.output().get_shape() != ov::Shape{1, 5040, 26} ||
        model_.input().get_element_type() != ov::element::f32 ||
        model_.output().get_element_type() != ov::element::f32) {
        throw std::runtime_error("ZJU buff model: expected float32 [1,3,384,640] -> [1,5040,26]");
    }
    request_ = model_.create_infer_request();
}
BuffDetector::~BuffDetector() = default;

std::vector<DetectedBuff> BuffDetector::detect_with_keypoints(const cv::Mat& image) {
    if (image.empty()) return {};
    LetterboxInfo info;
    const cv::Mat padded = letterbox_image(image, info, input_size_);
    const cv::Mat blob = cv::dnn::blobFromImage(padded, 1.0 / 255.0, {}, {}, true);
    auto tensor = request_.get_input_tensor();
    std::copy_n(blob.ptr<float>(), blob.total(), tensor.data<float>());
    request_.infer();
    return decode_detections(request_.get_output_tensor().data<const float>(), 5040, 26, info, config_);
}
std::vector<BuffDetection> BuffDetector::detect(const cv::Mat& image) {
    std::vector<BuffDetection> result;
    for (const auto& item : detect_with_keypoints(image)) result.push_back(item.detection);
    return result;
}
} // namespace buff_algo
