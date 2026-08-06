#include "fay_capture/capture_service.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <utility>

#include "fays_atrak/fays_vikit.h"

namespace fay_capture {
namespace {

template <std::size_t N>
std::string bounded_string(const char (&value)[N]) {
    return std::string(value, ::strnlen(value, N));
}

void write_extrinsics(std::ostream& out, const AtrakExtrinsics& value) {
    out << "{\"rotation_row_major\":[";
    for (std::size_t index = 0; index < 9U; ++index) {
        if (index != 0U) out << ',';
        out << value.rot[index];
    }
    out << "],\"translation_m\":[" << value.trans[0] << ',' << value.trans[1] << ','
        << value.trans[2] << "]}";
}

bool plausible_noise(double value) {
    return std::isfinite(value) && value >= 0.0 && value < 100.0;
}

void write_noise(std::ostream& out, double value) {
    if (plausible_noise(value)) out << value;
    else out << "null";
}

bool save_sensor_metadata(void* handle, const std::filesystem::path& directory,
                          std::string& error) {
    if (FAYS_VIK_DumpCalib(handle, directory.c_str()) != EXIT_SUCCESS) {
        error = "FAYS_VIK_DumpCalib failed";
        return false;
    }

    ViKitDeviceInfo device{};
    AtrakCalibrationParam calibration{};
    if (FAYS_VIK_GetDeviceInfo(handle, &device) != EXIT_SUCCESS ||
        FAYS_VIK_GetCalibrationParam(handle, &calibration) != EXIT_SUCCESS) {
        error = "cannot query device/calibration metadata";
        return false;
    }

    std::ofstream out(directory / "sensor_metadata.json", std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        error = "cannot create sensor_metadata.json";
        return false;
    }
    out << std::setprecision(17)
        << "{\n  \"device\":{\"firmware_version\":\"" << bounded_string(device.firmware_version)
        << "\",\"model\":\"" << bounded_string(device.device_model)
        << "\",\"serial_number\":\"" << bounded_string(device.serial_number)
        << "\",\"camera_count\":" << device.camera_nums << ",\"imu_count\":"
        << device.imu_nums << "},\n  \"camera_chain\":{\"downsize_ratio\":"
        << calibration.cameras.downsize_ratio << ",\"cameras\":[";
    const std::uint32_t camera_count = std::min<std::uint32_t>(
        calibration.cameras.num_of_cams, FAYS_ATRAK_MAX_CAMERAS);
    for (std::uint32_t index = 0; index < camera_count; ++index) {
        if (index != 0U) out << ',';
        const AtrakCamParam& camera = calibration.cameras.cameras[index];
        const AtrakIntrinsics& intrinsics = camera.intrinsics;
        out << "{\"camera_id\":" << static_cast<unsigned>(camera.cam_id)
            << ",\"available_mask\":" << static_cast<unsigned>(camera.available_mask)
            << ",\"intrinsics\":{\"camera_model\":"
            << static_cast<unsigned>(intrinsics.cam_model) << ",\"width\":" << intrinsics.width
            << ",\"height\":" << intrinsics.height << ",\"fx\":" << intrinsics.fx
            << ",\"fy\":" << intrinsics.fy << ",\"cx\":" << intrinsics.cx
            << ",\"cy\":" << intrinsics.cy << ",\"distortion_model\":"
            << static_cast<unsigned>(intrinsics.distortion_model) << ",\"distortion\":[";
        for (std::size_t coefficient = 0; coefficient < 8U; ++coefficient) {
            if (coefficient != 0U) out << ',';
            out << intrinsics.distortion[coefficient];
        }
        out << "]},\"T_camera_from_previous_camera\":";
        write_extrinsics(out, camera.T_cn_cnm1);
        out << ",\"T_camera_from_imu\":";
        write_extrinsics(out, camera.T_cn_imu);
        out << ",\"timeshift_imu_minus_camera_seconds\":" << camera.timeshift_cam_imu << '}';
    }
    const bool noise_valid = plausible_noise(calibration.imu.accelerometer_noise_density) &&
                             plausible_noise(calibration.imu.accelerometer_random_walk) &&
                             plausible_noise(calibration.imu.gyroscope_noise_density) &&
                             plausible_noise(calibration.imu.gyroscope_random_walk);
    out << "]},\n  \"imu\":{\"update_rate_hz\":" << calibration.imu.update_rate
        << ",\"noise_fields_valid\":" << (noise_valid ? "true" : "false")
        << ",\"accelerometer_noise_density\":";
    write_noise(out, calibration.imu.accelerometer_noise_density);
    out << ",\"accelerometer_random_walk\":";
    write_noise(out, calibration.imu.accelerometer_random_walk);
    out << ",\"gyroscope_noise_density\":";
    write_noise(out, calibration.imu.gyroscope_noise_density);
    out << ",\"gyroscope_random_walk\":";
    write_noise(out, calibration.imu.gyroscope_random_walk);
    out << "}\n}\n";
    if (!out) {
        error = "write sensor_metadata.json failed";
        return false;
    }
    return true;
}

}  // namespace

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
                                           options_.vio_eye_height,
                                           options_.video_frame_rate,
                                           options_.mpp_fixed_qp,
                                           options_.h265_backend}) {}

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
    sdk_version_ = sdk_version;
    if (!recorder_.start(options_.config_path, sdk_version, error)) {
        (void)FAYS_VIK_DestroyHandle(handle_);
        handle_ = nullptr;
        return false;
    }
    if (options_.mode != CaptureMode::Preview &&
        !save_sensor_metadata(handle_, recorder_.session_directory(), error)) {
        recorder_.stop();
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

bool CaptureService::start_recording(CaptureMode mode, std::string& error) {
    if (handle_ == nullptr) {
        error = "capture service is not running";
        return false;
    }
    if (!recorder_.start_recording(options_.config_path, sdk_version_, mode, error)) {
        return false;
    }
    if (!save_sensor_metadata(handle_, recorder_.session_directory(), error)) {
        recorder_.stop_recording();
        return false;
    }
    return true;
}

void CaptureService::stop_recording() {
    recorder_.stop_recording();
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
