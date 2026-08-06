#pragma once

#include <cstddef>
#include <filesystem>
#include <string>

#include "fay_capture/pipeline.hpp"
#include "fay_capture/recorder.hpp"

namespace fay_capture {

struct CaptureOptions {
    std::filesystem::path config_path;
    CaptureMode mode = CaptureMode::Preview;
    CaptureMode recording_mode = CaptureMode::Mpp;
    std::filesystem::path output_root = "recordings";
    std::size_t frame_pool_slots = 12U;
    std::size_t max_frame_bytes = 8U * 1024U * 1024U;
    std::size_t imu_queue_capacity = 65536U;
    double data_sync_interval_seconds = 0.0;
    std::string control_socket = "/tmp/fay_capture_control.sock";
    std::string preview_shm_name;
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

struct CaptureStatsSnapshot {
    PipelineStatsSnapshot pipeline;
    RecorderStatsSnapshot recorder;
};

class CaptureService {
public:
    explicit CaptureService(CaptureOptions options);
    ~CaptureService();

    CaptureService(const CaptureService&) = delete;
    CaptureService& operator=(const CaptureService&) = delete;

    bool start(std::string& error);
    bool start_recording(CaptureMode mode, std::string& error);
    void stop_recording();
    void stop();

    [[nodiscard]] bool running() const noexcept { return handle_ != nullptr; }
    [[nodiscard]] bool healthy() const noexcept { return recorder_.stats().healthy; }
    [[nodiscard]] bool recording() const noexcept { return recorder_.recording(); }
    [[nodiscard]] CaptureStatsSnapshot stats() const noexcept;
    [[nodiscard]] const std::filesystem::path& session_directory() const noexcept {
        return recorder_.session_directory();
    }

private:
    CaptureOptions options_;
    CapturePipeline pipeline_;
    Recorder recorder_;
    std::string sdk_version_;
    void* handle_ = nullptr;
};

}  // namespace fay_capture
