#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>
#include <vector>

#include "fay_capture/pipeline.hpp"
#include "fay_capture/spsc_ring.hpp"

namespace fay_capture {

struct MppEncoderOptions {
    std::filesystem::path output_path;
    std::filesystem::path index_path;
    double frame_rate = 25.0;
    std::size_t frame_slots = 16U;
    std::size_t max_frame_bytes = 0U;
    std::uint32_t fixed_qp = 18U;
};

struct MppEncoderStats {
    std::uint64_t frames_enqueued = 0;
    std::uint64_t frames_encoded = 0;
    std::uint64_t frames_dropped = 0;
    bool healthy = true;
};

// Bounded producer feeding Rockchip's GStreamer MPP H.265 encoder. The default
// fixed QP 18 is a quality/size compromise; unlike FFV1 it is not mathematically
// lossless.
class MppEncoder {
public:
    explicit MppEncoder(MppEncoderOptions options);
    ~MppEncoder();

    MppEncoder(const MppEncoder&) = delete;
    MppEncoder& operator=(const MppEncoder&) = delete;

    bool start(std::string& error);
    void stop();
    bool try_enqueue(const FrameSlot& source) noexcept;
    [[nodiscard]] MppEncoderStats stats() const noexcept;

private:
    bool open_output(const FrameMetadata& metadata, std::string& error);
    void run();
    void fail(const std::string& message) noexcept;

    MppEncoderOptions options_;
    std::vector<FrameSlot> frames_;
    SpscRing<std::uint32_t> free_slots_;
    SpscRing<std::uint32_t> ready_slots_;
    std::atomic<bool> running_{false};
    std::atomic<bool> healthy_{true};
    std::thread worker_;
    void* pipe_ = nullptr;
    std::unique_ptr<std::ofstream> index_;
    std::uint64_t video_frame_index_ = 0;
    std::atomic<std::uint64_t> frames_enqueued_{0};
    std::atomic<std::uint64_t> frames_encoded_{0};
    std::atomic<std::uint64_t> frames_dropped_{0};
};

}  // namespace fay_capture
