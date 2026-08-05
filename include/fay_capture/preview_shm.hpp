#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "fay_capture/pipeline.hpp"

namespace fay_capture {

constexpr std::uint32_t kPreviewShmMagic = 0x50594146U;  // "FAYP"
constexpr std::uint16_t kPreviewShmVersion = 1U;

// The header remains naturally aligned because it contains an atomic sequence
// counter. A writer marks it odd while copying and even once the frame is ready.
struct alignas(64) PreviewShmHeader {
    std::uint32_t magic = kPreviewShmMagic;
    std::uint16_t version = kPreviewShmVersion;
    std::uint16_t header_bytes = 0;
    std::uint32_t capacity_bytes = 0;
    std::uint32_t data_bytes = 0;
    std::atomic<std::uint64_t> generation{0};
    std::uint64_t stream_sequence = 0;
    std::uint64_t sensor_timestamp_ns = 0;
    std::uint64_t host_monotonic_ns = 0;
    std::int32_t sdk_sequence = 0;
    std::int32_t device_id = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t channels = 0;
    std::int16_t encoding = 0;
    std::uint16_t reserved = 0;
    std::uint32_t step = 0;
    std::uint64_t published_monotonic_ns = 0;
    std::uint8_t padding[48]{};
};

struct PreviewFrame {
    FrameMetadata metadata;
    std::uint64_t published_monotonic_ns = 0;
    std::vector<std::uint8_t> pixels;
};

class PreviewPublisher {
public:
    PreviewPublisher(std::string shm_name, std::size_t capacity_bytes);
    ~PreviewPublisher();

    PreviewPublisher(const PreviewPublisher&) = delete;
    PreviewPublisher& operator=(const PreviewPublisher&) = delete;

    [[nodiscard]] bool open(std::string& error);
    void publish(const FrameSlot& slot) noexcept;

private:
    std::string shm_name_;
    std::size_t capacity_bytes_ = 0;
    int fd_ = -1;
    void* mapping_ = nullptr;
    std::size_t mapping_bytes_ = 0;
    PreviewShmHeader* header_ = nullptr;
    std::uint8_t* pixels_ = nullptr;
};

class PreviewReader {
public:
    explicit PreviewReader(std::string shm_name);
    ~PreviewReader();

    PreviewReader(const PreviewReader&) = delete;
    PreviewReader& operator=(const PreviewReader&) = delete;

    [[nodiscard]] bool open(std::string& error);
    [[nodiscard]] bool read_latest(PreviewFrame& frame) noexcept;

private:
    std::string shm_name_;
    int fd_ = -1;
    void* mapping_ = nullptr;
    std::size_t mapping_bytes_ = 0;
    const PreviewShmHeader* header_ = nullptr;
    const std::uint8_t* pixels_ = nullptr;
};

}  // namespace fay_capture
