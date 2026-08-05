#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "fay_capture/pipeline.hpp"

namespace fay_capture {

// This is a lossy, real-time transport. Producer-side capture never waits for a
// VIO consumer; a slow consumer receives the newest complete samples it can keep up with.
constexpr std::uint32_t kVioInputShmMagic = 0x56594146U;  // "FAYV"
constexpr std::uint16_t kVioInputShmVersion = 1U;

struct alignas(64) VioInputShmHeader {
    std::uint32_t magic = kVioInputShmMagic;
    std::uint16_t version = kVioInputShmVersion;
    std::uint16_t header_bytes = 0;
    std::uint32_t frame_slots = 0;
    std::uint32_t frame_slot_bytes = 0;
    std::uint32_t frame_capacity_bytes = 0;
    std::uint32_t imu_slots = 0;
    std::uint32_t imu_slot_bytes = 0;
    std::uint32_t image_width = 0;
    std::uint32_t eye_height = 0;
    std::atomic<std::uint64_t> frame_sequence{0};
    std::atomic<std::uint64_t> imu_sequence{0};
};

struct alignas(64) VioFrameSlotHeader {
    std::atomic<std::uint64_t> generation{0};
    FrameMetadata metadata;
};

struct alignas(64) VioImuSlot {
    std::atomic<std::uint64_t> generation{0};
    ImuSample sample;
};

struct VioInputFrame {
    FrameMetadata metadata;
    std::vector<std::uint8_t> pixels;
};

struct VioInputStatsSnapshot {
    std::uint64_t frames_published = 0;
    std::uint64_t frames_rejected = 0;
    std::uint64_t imu_published = 0;
};

class VioInputPublisher {
public:
    VioInputPublisher(std::string shm_name, std::uint32_t frame_slots,
                      std::uint32_t imu_slots, std::uint32_t image_width,
                      std::uint32_t eye_height);
    ~VioInputPublisher();

    VioInputPublisher(const VioInputPublisher&) = delete;
    VioInputPublisher& operator=(const VioInputPublisher&) = delete;

    [[nodiscard]] bool open(std::string& error);
    void publish_frame(const FrameSlot& source) noexcept;
    void publish_imu(const ImuSample& sample) noexcept;
    [[nodiscard]] VioInputStatsSnapshot stats() const noexcept;

private:
    std::string shm_name_;
    std::uint32_t frame_slots_ = 0;
    std::uint32_t imu_slots_ = 0;
    std::uint32_t image_width_ = 0;
    std::uint32_t eye_height_ = 0;
    std::uint32_t frame_capacity_bytes_ = 0;
    std::uint32_t frame_slot_bytes_ = 0;
    std::uint32_t imu_slot_bytes_ = 0;
    int fd_ = -1;
    void* mapping_ = nullptr;
    std::size_t mapping_bytes_ = 0;
    VioInputShmHeader* header_ = nullptr;
    std::uint8_t* frame_base_ = nullptr;
    std::uint8_t* imu_base_ = nullptr;
    std::atomic<std::uint64_t> frames_published_{0};
    std::atomic<std::uint64_t> frames_rejected_{0};
    std::atomic<std::uint64_t> imu_published_{0};
};

class VioInputReader {
public:
    explicit VioInputReader(std::string shm_name);
    ~VioInputReader();

    VioInputReader(const VioInputReader&) = delete;
    VioInputReader& operator=(const VioInputReader&) = delete;

    [[nodiscard]] bool open(std::string& error);
    [[nodiscard]] bool read_next_frame(VioInputFrame& frame, std::uint64_t& skipped) noexcept;
    [[nodiscard]] bool read_next_imu(ImuSample& sample, std::uint64_t& skipped) noexcept;
    [[nodiscard]] std::uint32_t image_width() const noexcept;
    [[nodiscard]] std::uint32_t eye_height() const noexcept;

private:
    std::string shm_name_;
    int fd_ = -1;
    void* mapping_ = nullptr;
    std::size_t mapping_bytes_ = 0;
    const VioInputShmHeader* header_ = nullptr;
    const std::uint8_t* frame_base_ = nullptr;
    const std::uint8_t* imu_base_ = nullptr;
    std::uint64_t next_frame_sequence_ = 0;
    std::uint64_t next_imu_sequence_ = 0;
};

}  // namespace fay_capture
