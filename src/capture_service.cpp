#include "fay_capture/capture_service.hpp"

#include <cstdlib>
#include <exception>
#include <utility>

#include "fays_atrak/fays_vikit.h"

namespace fay_capture {

CaptureService::CaptureService(CaptureOptions options)
    : options_(std::move(options)),
      pipeline_(options_.frame_pool_slots, options_.max_frame_bytes,
                options_.imu_queue_capacity),
      recorder_(pipeline_, RecorderOptions{options_.mode,
                                           options_.output_root,
                                           options_.data_sync_interval_seconds,
                                           options_.preview_shm_name,
                                           options_.max_frame_bytes,
                                           options_.preview_fps,
                                           options_.vio_shm_name,
                                           options_.vio_frame_slots,
                                           options_.vio_imu_slots,
                                           options_.vio_image_width,
                                           options_.vio_eye_height}) {}

CaptureService::~CaptureService() {
    stop();
}

bool CaptureService::start(std::string& error) {
    if (handle_ != nullptr) {
        error = "capture service is already running";
        return false;
    }

    if (FAYS_VIK_CreateHandleWithConfig(&handle_, options_.config_path.c_str()) != EXIT_SUCCESS ||
        handle_ == nullptr) {
        handle_ = nullptr;
        error = "FAYS_VIK_CreateHandleWithConfig failed";
        return false;
    }

    const char* version = FAYS_VIK_GetVersion(handle_);
    const std::string sdk_version = version == nullptr ? "unknown" : version;
    if (!recorder_.start(options_.config_path, sdk_version, error)) {
        (void)FAYS_VIK_DestroyHandle(handle_);
        handle_ = nullptr;
        return false;
    }

    pipeline_.set_accepting(true);
    const int image_result = FAYS_VIK_RegisterStereoImageCallback(
        handle_, [this](AtrakImage* image) { pipeline_.push_image(image); });
    const int imu_result = FAYS_VIK_RegisterImuCallback(
        handle_, [this](const AtrakIMU& imu) { pipeline_.push_imu(imu); });

    if (image_result != EXIT_SUCCESS || imu_result != EXIT_SUCCESS) {
        error = "failed to register SDK callbacks";
        pipeline_.set_accepting(false);
        (void)FAYS_VIK_DestroyHandle(handle_);
        handle_ = nullptr;
        recorder_.stop();
        return false;
    }
    return true;
}

void CaptureService::stop() {
    pipeline_.set_accepting(false);
    if (handle_ != nullptr) {
        (void)FAYS_VIK_DestroyHandle(handle_);
        handle_ = nullptr;
    }
    recorder_.stop();
}

CaptureStatsSnapshot CaptureService::stats() const noexcept {
    return CaptureStatsSnapshot{pipeline_.stats(), recorder_.stats()};
}

}  // namespace fay_capture
