#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <vector>

#include "fays_atrak/fays_atrak_types.h"
#include "fay_capture/spsc_ring.hpp"

namespace fay_capture {

inline std::uint64_t monotonic_now_ns() noexcept {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

struct FrameMetadata {
    std::uint64_t stream_sequence = 0;
    std::uint64_t sensor_timestamp_ns = 0;
    std::uint64_t host_monotonic_ns = 0;
    std::int32_t sdk_sequence = 0;
    std::int32_t device_id = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t channels = 0;
    std::int16_t encoding = 0;
    std::uint32_t step = 0;
    std::uint32_t data_bytes = 0;
};

struct FrameSlot {
    explicit FrameSlot(std::size_t capacity)
        : data(std::make_unique<std::uint8_t[]>(capacity)), capacity_bytes(capacity) {}

    FrameSlot(FrameSlot&&) noexcept = default;
    FrameSlot& operator=(FrameSlot&&) noexcept = default;
    FrameSlot(const FrameSlot&) = delete;
    FrameSlot& operator=(const FrameSlot&) = delete;

    std::unique_ptr<std::uint8_t[]> data;
    std::size_t capacity_bytes = 0;
    FrameMetadata metadata;
};

struct ImuSample {
    std::uint64_t stream_sequence = 0;
    std::uint64_t sensor_timestamp_ns = 0;
    std::uint64_t host_monotonic_ns = 0;
    double gyro[3]{};
    double acc[3]{};
};

struct PipelineStatsSnapshot {
    std::uint64_t images_received = 0;
    std::uint64_t images_dropped_no_slot = 0;
    std::uint64_t images_dropped_invalid = 0;
    std::uint64_t images_dropped_oversize = 0;
    std::uint64_t imu_received = 0;
    std::uint64_t imu_dropped_queue_full = 0;
    std::size_t ready_frames = 0;
    std::size_t free_frames = 0;
    std::size_t recycle_frames = 0;
    std::size_t queued_imu = 0;
};

class CapturePipeline {
public:
    CapturePipeline(std::size_t frame_slots, std::size_t max_frame_bytes,
                    std::size_t imu_capacity)
        : free_frames_(frame_slots), ready_frames_(frame_slots), recycle_frames_(frame_slots),
          imu_queue_(imu_capacity) {
        if (frame_slots < 2U || max_frame_bytes == 0U || imu_capacity < 2U) {
            throw std::invalid_argument("invalid pipeline capacity");
        }
        frames_.reserve(frame_slots);
        for (std::size_t i = 0; i < frame_slots; ++i) {
            frames_.emplace_back(max_frame_bytes);
            if (!free_frames_.push(static_cast<std::uint32_t>(i))) {
                throw std::runtime_error("failed to initialize frame pool");
            }
        }
    }

    void set_accepting(bool accepting) noexcept {
        accepting_.store(accepting, std::memory_order_release);
        wake_writer();
    }

    void push_image(const AtrakImage* image) noexcept {
        if (!accepting_.load(std::memory_order_acquire)) {
            return;
        }
        if (image == nullptr || image->data == nullptr || image->bytes == 0U || image->width <= 0 ||
            image->height <= 0 || image->channel <= 0) {
            images_dropped_invalid_.fetch_add(1U, std::memory_order_relaxed);
            return;
        }

        std::uint32_t slot_index = 0;
        if (!free_frames_.pop(slot_index)) {
            images_dropped_no_slot_.fetch_add(1U, std::memory_order_relaxed);
            return;
        }

        FrameSlot& slot = frames_[slot_index];
        if (static_cast<std::size_t>(image->bytes) > slot.capacity_bytes) {
            images_dropped_oversize_.fetch_add(1U, std::memory_order_relaxed);
            (void)recycle_frames_.push(slot_index);
            wake_writer();
            return;
        }

        const std::uint64_t sequence = image_sequence_.fetch_add(1U, std::memory_order_relaxed);
        slot.metadata = FrameMetadata{
            sequence,
            static_cast<std::uint64_t>(image->timestamp),
            monotonic_now_ns(),
            image->seq,
            image->device_id,
            static_cast<std::uint32_t>(image->width),
            static_cast<std::uint32_t>(image->height),
            static_cast<std::uint32_t>(image->channel),
            image->encoding,
            static_cast<std::uint32_t>(image->step),
            static_cast<std::uint32_t>(image->bytes)};
        std::memcpy(slot.data.get(), image->data, static_cast<std::size_t>(image->bytes));

        if (!ready_frames_.push(slot_index)) {
            images_dropped_no_slot_.fetch_add(1U, std::memory_order_relaxed);
            (void)recycle_frames_.push(slot_index);
            wake_writer();
            return;
        }
        images_received_.fetch_add(1U, std::memory_order_relaxed);
        wake_writer();
    }

    void push_imu(const AtrakIMU& imu) noexcept {
        if (!accepting_.load(std::memory_order_acquire)) {
            return;
        }
        ImuSample sample;
        sample.stream_sequence = imu_sequence_.fetch_add(1U, std::memory_order_relaxed);
        sample.sensor_timestamp_ns = static_cast<std::uint64_t>(imu.timestamp);
        sample.host_monotonic_ns = monotonic_now_ns();
        for (std::size_t i = 0; i < 3U; ++i) {
            sample.gyro[i] = imu.gyro[i];
            sample.acc[i] = imu.acc[i];
        }
        if (!imu_queue_.push(sample)) {
            imu_dropped_queue_full_.fetch_add(1U, std::memory_order_relaxed);
            return;
        }
        imu_received_.fetch_add(1U, std::memory_order_relaxed);
    }

    bool pop_frame(std::uint32_t& slot_index) noexcept {
        return ready_frames_.pop(slot_index);
    }

    bool pop_imu(ImuSample& sample) noexcept {
        return imu_queue_.pop(sample);
    }

    bool pop_recycle_frame(std::uint32_t& slot_index) noexcept {
        return recycle_frames_.pop(slot_index);
    }

    FrameSlot& frame(std::uint32_t slot_index) noexcept {
        return frames_[slot_index];
    }

    void release_frame(std::uint32_t slot_index) noexcept {
        (void)free_frames_.push(slot_index);
    }

    void wait_for_data(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(wait_mutex_);
        wait_cv_.wait_for(lock, timeout);
    }

    void wake_writer() noexcept {
        wait_cv_.notify_one();
    }

    [[nodiscard]] PipelineStatsSnapshot stats() const noexcept {
        return PipelineStatsSnapshot{
            images_received_.load(std::memory_order_relaxed),
            images_dropped_no_slot_.load(std::memory_order_relaxed),
            images_dropped_invalid_.load(std::memory_order_relaxed),
            images_dropped_oversize_.load(std::memory_order_relaxed),
            imu_received_.load(std::memory_order_relaxed),
            imu_dropped_queue_full_.load(std::memory_order_relaxed),
            ready_frames_.size_approx(),
            free_frames_.size_approx(),
            recycle_frames_.size_approx(),
            imu_queue_.size_approx()};
    }

private:
    std::vector<FrameSlot> frames_;
    SpscRing<std::uint32_t> free_frames_;
    SpscRing<std::uint32_t> ready_frames_;
    SpscRing<std::uint32_t> recycle_frames_;
    SpscRing<ImuSample> imu_queue_;

    std::atomic<bool> accepting_{false};
    std::atomic<std::uint64_t> image_sequence_{0};
    std::atomic<std::uint64_t> imu_sequence_{0};
    std::atomic<std::uint64_t> images_received_{0};
    std::atomic<std::uint64_t> images_dropped_no_slot_{0};
    std::atomic<std::uint64_t> images_dropped_invalid_{0};
    std::atomic<std::uint64_t> images_dropped_oversize_{0};
    std::atomic<std::uint64_t> imu_received_{0};
    std::atomic<std::uint64_t> imu_dropped_queue_full_{0};

    std::mutex wait_mutex_;
    std::condition_variable wait_cv_;
};

}  // namespace fay_capture
