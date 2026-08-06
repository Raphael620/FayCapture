#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <optional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "fay_capture/pipeline.hpp"
#include "fay_capture/ffv1_encoder.hpp"
#include "fay_capture/mpp_encoder.hpp"
#include "fay_capture/preview_shm.hpp"
#include "fay_capture/record_format.hpp"
#include "fay_capture/vio_input_shm.hpp"

namespace fay_capture {

enum class CaptureMode {
    Preview,
    Raw,
    Ffv1,
    Mpp,
};

struct RecorderOptions {
    CaptureMode mode = CaptureMode::Preview;
    std::filesystem::path output_root = "recordings";
    double data_sync_interval_seconds = 0.0;
    std::string preview_shm_name;
    std::size_t preview_max_frame_bytes = 0;
    double preview_fps = 10.0;
    std::string vio_shm_name;
    std::uint32_t vio_frame_slots = 12U;
    std::uint32_t vio_imu_slots = 8192U;
    std::uint32_t vio_image_width = 640U;
    std::uint32_t vio_eye_height = 400U;
    double video_frame_rate = 25.0;
    std::uint32_t mpp_fixed_qp = 18U;
    H265Backend h265_backend = H265Backend::Auto;
};

struct RecorderStatsSnapshot {
    std::uint64_t images_written = 0;
    std::uint64_t image_bytes_written = 0;
    std::uint64_t imu_written = 0;
    std::uint64_t image_timestamp_regressions = 0;
    std::uint64_t imu_timestamp_regressions = 0;
    std::uint64_t image_sdk_sequence_gaps = 0;
    std::uint64_t image_timestamp_gap_events = 0;
    std::uint64_t estimated_sensor_frames_missing = 0;
    std::uint64_t video_frames_encoded = 0;
    std::uint64_t video_frames_dropped = 0;
    bool healthy = true;
};

class Recorder {
public:
    Recorder(CapturePipeline& pipeline, RecorderOptions options);
    ~Recorder();

    Recorder(const Recorder&) = delete;
    Recorder& operator=(const Recorder&) = delete;

    bool start(const std::filesystem::path& config_path, const std::string& sdk_version,
               std::string& error);
    bool start_recording(const std::filesystem::path& config_path, const std::string& sdk_version,
                         CaptureMode mode, std::string& error);
    void stop_recording();
    void stop();

    [[nodiscard]] RecorderStatsSnapshot stats() const noexcept;
    [[nodiscard]] bool recording() const noexcept {
        return recording_.load(std::memory_order_acquire);
    }
    [[nodiscard]] const std::filesystem::path& session_directory() const noexcept {
        return session_directory_;
    }

private:
    struct ImuSyncPoint {
        std::uint64_t sequence = 0;
        std::uint64_t timestamp_ns = 0;
    };

    struct PendingFrameSync {
        std::uint64_t stream_sequence = 0;
        std::int32_t sdk_sequence = 0;
        std::uint64_t timestamp_ns = 0;
        std::uint64_t previous_timestamp_ns = 0;
    };

    bool open_outputs(const std::filesystem::path& config_path, const std::string& sdk_version,
                      CaptureMode mode, std::string& error);
    void close_outputs();
    void run();
    bool drain_imu();
    bool write_frame(std::uint32_t slot_index);
    void finalize_pending_sync();
    bool sync_data_files();
    void write_manifest(const std::filesystem::path& config_path,
                        const std::string& sdk_version, bool final);
    void fail(const std::string& message);
    [[nodiscard]] RecorderStatsSnapshot stats_unlocked() const noexcept;

    CapturePipeline& pipeline_;
    RecorderOptions options_;
    std::filesystem::path session_directory_;
    std::filesystem::path config_path_;
    std::string sdk_version_;

    int stereo_fd_ = -1;
    int imu_fd_ = -1;
    std::ofstream imu_csv_;
    std::ofstream frames_csv_;
    std::ofstream sync_csv_;
    std::uint64_t stereo_offset_ = 0;

    std::atomic<bool> running_{false};
    std::atomic<bool> healthy_{true};
    std::thread writer_thread_;
    mutable std::mutex output_mutex_;
    std::atomic<bool> recording_{false};
    CaptureMode recording_mode_ = CaptureMode::Preview;

    std::deque<ImuSyncPoint> imu_sync_points_;
    std::optional<PendingFrameSync> pending_frame_sync_;
    std::uint64_t previous_frame_timestamp_ns_ = 0;
    std::uint64_t last_image_timestamp_ns_ = 0;
    std::uint64_t last_imu_timestamp_ns_ = 0;
    std::uint64_t nominal_image_interval_ns_ = 0;
    std::int32_t previous_sdk_sequence_ = 0;
    bool has_previous_sdk_sequence_ = false;
    std::uint64_t last_sync_monotonic_ns_ = 0;
    std::uint64_t last_preview_publish_ns_ = 0;
    std::unique_ptr<PreviewPublisher> preview_publisher_;
    std::unique_ptr<VioInputPublisher> vio_input_publisher_;
    std::unique_ptr<Ffv1Encoder> ffv1_encoder_;
    std::unique_ptr<MppEncoder> mpp_encoder_;

    std::atomic<std::uint64_t> images_written_{0};
    std::atomic<std::uint64_t> image_bytes_written_{0};
    std::atomic<std::uint64_t> imu_written_{0};
    std::atomic<std::uint64_t> image_timestamp_regressions_{0};
    std::atomic<std::uint64_t> imu_timestamp_regressions_{0};
    std::atomic<std::uint64_t> image_sdk_sequence_gaps_{0};
    std::atomic<std::uint64_t> image_timestamp_gap_events_{0};
    std::atomic<std::uint64_t> estimated_sensor_frames_missing_{0};
};

}  // namespace fay_capture
