#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <rknn_api.h>

namespace fay_capture {

class RknnModel {
public:
    RknnModel() = default;
    ~RknnModel();

    RknnModel(const RknnModel&) = delete;
    RknnModel& operator=(const RknnModel&) = delete;

    bool open(const std::filesystem::path& path, rknn_core_mask core_mask,
              std::string& error);
    bool infer(const std::uint8_t* input, std::size_t bytes,
               std::vector<std::vector<float>>& outputs, std::string& error);

    [[nodiscard]] std::uint32_t input_width() const noexcept { return input_width_; }
    [[nodiscard]] std::uint32_t input_height() const noexcept { return input_height_; }
    [[nodiscard]] std::uint32_t input_channels() const noexcept { return input_channels_; }
    [[nodiscard]] const std::vector<rknn_tensor_attr>& output_attributes() const noexcept {
        return output_attributes_;
    }

private:
    void close() noexcept;

    rknn_context context_ = 0;
    std::vector<std::uint8_t> model_bytes_;
    rknn_tensor_attr input_attribute_{};
    std::vector<rknn_tensor_attr> output_attributes_;
    std::uint32_t input_width_ = 0;
    std::uint32_t input_height_ = 0;
    std::uint32_t input_channels_ = 0;
};

}  // namespace fay_capture
