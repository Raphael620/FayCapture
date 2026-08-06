#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/dnn.hpp>

#ifdef FAY_HAS_RKNN
#include "fay_capture/rknn_model.hpp"
#endif

namespace fay_capture {

// Small common inference wrapper used by the hand tracker.  The input is an
// RGB, uint8 image in model input dimensions.  RKNN keeps the existing zero
// copy-ish uint8 path; ONNX uses OpenCV DNN on CPU and performs the float
// conversion internally.
class HandModel {
public:
    HandModel() = default;
    ~HandModel() = default;

    HandModel(const HandModel&) = delete;
    HandModel& operator=(const HandModel&) = delete;

    bool open(const std::filesystem::path& path, int core_index, std::string& error);
    bool infer(const cv::Mat& rgb, std::vector<std::vector<float>>& outputs,
               std::string& error);

    [[nodiscard]] std::uint32_t input_width() const noexcept { return input_width_; }
    [[nodiscard]] std::uint32_t input_height() const noexcept { return input_height_; }
    [[nodiscard]] bool is_onnx() const noexcept { return backend_ == Backend::Onnx; }
    [[nodiscard]] const std::string& backend_name() const noexcept { return backend_name_; }
    [[nodiscard]] const std::vector<std::string>& output_names() const noexcept {
        return output_names_;
    }

private:
    enum class Backend { None, Rknn, Onnx };

    Backend backend_ = Backend::None;
    std::string backend_name_ = "uninitialized";
    std::uint32_t input_width_ = 0;
    std::uint32_t input_height_ = 0;
    std::vector<std::string> output_names_;
    cv::dnn::Net onnx_net_;
#ifdef FAY_HAS_RKNN
    std::unique_ptr<RknnModel> rknn_model_;
#endif
};

}  // namespace fay_capture
