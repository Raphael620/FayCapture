#include "fay_capture/hand_model.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <memory>

namespace fay_capture {
namespace {

std::string lower_extension(const std::filesystem::path& path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
    return extension;
}

}  // namespace

bool HandModel::open(const std::filesystem::path& path, int core_index, std::string& error) {
#ifndef FAY_HAS_RKNN
    (void)core_index;
#endif
    backend_ = Backend::None;
    backend_name_ = "uninitialized";
    output_names_.clear();
    input_width_ = 0;
    input_height_ = 0;
#ifdef FAY_HAS_RKNN
    rknn_model_.reset();
#endif
    onnx_net_ = cv::dnn::Net();

    const std::string extension = lower_extension(path);
    if (extension == ".rknn") {
#ifdef FAY_HAS_RKNN
        auto model = std::make_unique<RknnModel>();
        rknn_core_mask mask = RKNN_NPU_CORE_AUTO;
        if (core_index == 0) mask = RKNN_NPU_CORE_0;
        else if (core_index == 1) mask = RKNN_NPU_CORE_1;
        else if (core_index == 2) mask = RKNN_NPU_CORE_2;
        if (!model->open(path, mask, error)) return false;
        if (model->input_channels() != 3U || model->input_width() == 0U ||
            model->input_height() == 0U) {
            error = "RKNN hand model must have a static 3-channel input";
            return false;
        }
        input_width_ = model->input_width();
        input_height_ = model->input_height();
        output_names_.resize(model->output_attributes().size());
        rknn_model_ = std::move(model);
        backend_ = Backend::Rknn;
        backend_name_ = "rknn";
        return true;
#else
        error = "RKNN model requested but this build has no RKNN backend";
        return false;
#endif
    }
    if (extension != ".onnx") {
        error = "unsupported hand model extension: " + path.string();
        return false;
    }
    if (!std::filesystem::is_regular_file(path)) {
        error = "cannot open ONNX hand model: " + path.string();
        return false;
    }
    try {
        onnx_net_ = cv::dnn::readNetFromONNX(path.string());
        onnx_net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
        onnx_net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
        output_names_ = onnx_net_.getUnconnectedOutLayersNames();
        // The supplied MediaPipe conversions are static 256x256 models.  Both
        // detector and landmark networks use this same input size.
        input_width_ = 256U;
        input_height_ = 256U;
        backend_ = Backend::Onnx;
        backend_name_ = "onnx_cpu";
        return true;
    } catch (const cv::Exception& exception) {
        error = "cannot load ONNX hand model " + path.string() + ": " + exception.what();
        return false;
    }
}

bool HandModel::infer(const cv::Mat& rgb, std::vector<std::vector<float>>& outputs,
                      std::string& error) {
    if (backend_ == Backend::None || rgb.empty() || rgb.type() != CV_8UC3 ||
        rgb.cols != static_cast<int>(input_width_) ||
        rgb.rows != static_cast<int>(input_height_)) {
        error = "invalid hand model input image";
        return false;
    }
    const cv::Mat contiguous = rgb.isContinuous() ? rgb : rgb.clone();
    if (backend_ == Backend::Rknn) {
#ifdef FAY_HAS_RKNN
        return rknn_model_->infer(contiguous.ptr<std::uint8_t>(),
                                  contiguous.total() * contiguous.elemSize(), outputs, error);
#else
        error = "RKNN backend is not compiled";
        return false;
#endif
    }
    try {
        const cv::Mat blob = cv::dnn::blobFromImage(
            contiguous, 1.0 / 255.0, cv::Size(static_cast<int>(input_width_),
                                               static_cast<int>(input_height_)),
            cv::Scalar(), false, false, CV_32F);
        onnx_net_.setInput(blob, "image");
        std::vector<cv::Mat> raw;
        onnx_net_.forward(raw, output_names_);
        outputs.clear();
        outputs.reserve(raw.size());
        for (const cv::Mat& value : raw) {
            const cv::Mat flat = value.isContinuous() ? value.reshape(1, 1)
                                                       : value.clone().reshape(1, 1);
            std::vector<float> output;
            output.assign(flat.ptr<float>(), flat.ptr<float>() + flat.total());
            outputs.push_back(std::move(output));
        }
        return true;
    } catch (const cv::Exception& exception) {
        error = "ONNX hand inference failed: " + std::string(exception.what());
        return false;
    }
}

}  // namespace fay_capture
