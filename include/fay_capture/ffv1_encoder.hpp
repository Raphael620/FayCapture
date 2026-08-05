#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "fay_capture/pipeline.hpp"
#include "fay_capture/spsc_ring.hpp"

namespace fay_capture {

struct Ffv1EncoderOptions {
    std::filesystem::path output_path;
    std::filesystem::path index_path;
    double frame_rate = 25.0;
    std::size_t frame_slots = 16U;
    std::size_t max_frame_bytes = 0U;
};

struct Ffv1EncoderStats {
    std::uint64_t frames_enqueued = 0;
    std::uint64_t frames_encoded = 0;
    std::uint64_t frames_dropped = 0;
    bool healthy = true;
};

// A latest-independent, bounded FFV1 consumer. It owns preallocated copies of
// source frames, so slow video encoding cannot retain capture-pipeline slots or
// block SDK callbacks.
class Ffv1Encoder {
public:
    explicit Ffv1Encoder(Ffv1EncoderOptions options);
    ~Ffv1Encoder();

    Ffv1Encoder(const Ffv1Encoder&) = delete;
    Ffv1Encoder& operator=(const Ffv1Encoder&) = delete;

    [[nodiscard]] bool start(std::string& error);
    void stop();
    [[nodiscard]] bool try_enqueue(const FrameSlot& source) noexcept;
    [[nodiscard]] Ffv1EncoderStats stats() const noexcept;

private:
    bool open_output(const FrameMetadata& metadata, std::string& error);
    void run();
    void fail(const std::string& message) noexcept;

    Ffv1EncoderOptions options_;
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
