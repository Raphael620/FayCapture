#include "fay_capture/rknn_model.hpp"

#include <fstream>
#include <limits>

namespace fay_capture {

RknnModel::~RknnModel() {
    close();
}

void RknnModel::close() noexcept {
    if (context_ != 0) {
        (void)rknn_destroy(context_);
        context_ = 0;
    }
    model_bytes_.clear();
    output_attributes_.clear();
}

bool RknnModel::open(const std::filesystem::path& path, rknn_core_mask core_mask,
                     std::string& error) {
    close();
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input.is_open()) {
        error = "cannot open RKNN model: " + path.string();
        return false;
    }
    const std::streamsize size = input.tellg();
    if (size <= 0 || static_cast<std::uint64_t>(size) >
                         std::numeric_limits<std::uint32_t>::max()) {
        error = "invalid RKNN model size: " + path.string();
        return false;
    }
    input.seekg(0, std::ios::beg);
    model_bytes_.resize(static_cast<std::size_t>(size));
    if (!input.read(reinterpret_cast<char*>(model_bytes_.data()), size)) {
        error = "cannot read RKNN model: " + path.string();
        close();
        return false;
    }
    const int init = rknn_init(&context_, model_bytes_.data(),
                               static_cast<std::uint32_t>(model_bytes_.size()), 0, nullptr);
    if (init != RKNN_SUCC) {
        error = "rknn_init failed for " + path.string() + ": " + std::to_string(init);
        close();
        return false;
    }
    if (core_mask != RKNN_NPU_CORE_AUTO) {
        const int result = rknn_set_core_mask(context_, core_mask);
        if (result != RKNN_SUCC) {
            error = "rknn_set_core_mask failed: " + std::to_string(result);
            close();
            return false;
        }
    }
    rknn_input_output_num count{};
    if (rknn_query(context_, RKNN_QUERY_IN_OUT_NUM, &count, sizeof(count)) != RKNN_SUCC ||
        count.n_input != 1U || count.n_output == 0U) {
        error = "unsupported RKNN input/output count";
        close();
        return false;
    }
    input_attribute_ = {};
    input_attribute_.index = 0;
    if (rknn_query(context_, RKNN_QUERY_INPUT_ATTR, &input_attribute_,
                   sizeof(input_attribute_)) != RKNN_SUCC ||
        input_attribute_.n_dims != 4U || input_attribute_.fmt != RKNN_TENSOR_NHWC) {
        error = "RKNN model input must be static NHWC";
        close();
        return false;
    }
    input_height_ = input_attribute_.dims[1];
    input_width_ = input_attribute_.dims[2];
    input_channels_ = input_attribute_.dims[3];
    output_attributes_.resize(count.n_output);
    for (std::uint32_t index = 0; index < count.n_output; ++index) {
        output_attributes_[index] = {};
        output_attributes_[index].index = index;
        if (rknn_query(context_, RKNN_QUERY_OUTPUT_ATTR, &output_attributes_[index],
                       sizeof(rknn_tensor_attr)) != RKNN_SUCC) {
            error = "cannot query RKNN output " + std::to_string(index);
            close();
            return false;
        }
    }
    return true;
}

bool RknnModel::infer(const std::uint8_t* input, std::size_t bytes,
                      std::vector<std::vector<float>>& outputs, std::string& error) {
    const std::size_t expected = static_cast<std::size_t>(input_width_) * input_height_ *
                                 input_channels_;
    if (context_ == 0 || input == nullptr || bytes != expected) {
        error = "invalid RKNN input buffer";
        return false;
    }
    rknn_input descriptor{};
    descriptor.index = 0;
    descriptor.buf = const_cast<std::uint8_t*>(input);
    descriptor.size = static_cast<std::uint32_t>(bytes);
    descriptor.pass_through = 0;
    descriptor.type = RKNN_TENSOR_UINT8;
    descriptor.fmt = RKNN_TENSOR_NHWC;
    int result = rknn_inputs_set(context_, 1U, &descriptor);
    if (result == RKNN_SUCC) result = rknn_run(context_, nullptr);
    if (result != RKNN_SUCC) {
        error = "RKNN inference failed: " + std::to_string(result);
        return false;
    }
    std::vector<rknn_output> raw(output_attributes_.size());
    for (std::size_t index = 0; index < raw.size(); ++index) {
        raw[index].index = static_cast<std::uint32_t>(index);
        raw[index].want_float = 1;
        raw[index].is_prealloc = 0;
    }
    result = rknn_outputs_get(context_, static_cast<std::uint32_t>(raw.size()), raw.data(), nullptr);
    if (result != RKNN_SUCC) {
        error = "rknn_outputs_get failed: " + std::to_string(result);
        return false;
    }
    outputs.resize(raw.size());
    for (std::size_t index = 0; index < raw.size(); ++index) {
        const auto count = output_attributes_[index].n_elems;
        const auto* values = static_cast<const float*>(raw[index].buf);
        outputs[index].assign(values, values + count);
    }
    (void)rknn_outputs_release(context_, static_cast<std::uint32_t>(raw.size()), raw.data());
    return true;
}

}  // namespace fay_capture
