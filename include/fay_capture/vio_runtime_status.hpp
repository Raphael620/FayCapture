#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>

namespace fay_capture {

struct VioRuntimeStatus {
    std::string algorithm;
    std::uint64_t frames = 0;
    std::uint64_t poses = 0;
    std::uint64_t dropped_frames = 0;
    double latest_ms = 0.0;
    double average_ms = 0.0;
};

inline void write_vio_runtime_status(const std::filesystem::path& path,
                                     const VioRuntimeStatus& status) {
    if (path.empty()) return;
    const std::filesystem::path temporary = path.string() + ".tmp";
    std::ofstream output(temporary, std::ios::out | std::ios::trunc);
    if (!output.is_open()) return;
    output << std::setprecision(10)
           << "{\"available\":true,\"algorithm\":\"" << status.algorithm
           << "\",\"frames\":" << status.frames << ",\"poses\":" << status.poses
           << ",\"dropped_frames\":" << status.dropped_frames
           << ",\"latest_ms\":" << status.latest_ms
           << ",\"average_ms\":" << status.average_ms << "}";
    output.close();
    std::error_code error;
    std::filesystem::rename(temporary, path, error);
    if (error) (void)std::filesystem::remove(temporary);
}

}  // namespace fay_capture
