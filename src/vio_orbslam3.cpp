#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "System.h"
#include "fay_capture/vio_input_shm.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) { g_stop.store(true, std::memory_order_relaxed); }

struct Options {
    std::string shm_name = "/fay_capture_vio";
    std::filesystem::path vocabulary_path;
    std::filesystem::path settings_path;
    std::filesystem::path trajectory_path = "/tmp/fay_orbslam3_trajectory.csv";
    int status_interval_ms = 1000;
};

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " --vocabulary PATH --settings PATH [options]\n"
              << "  --shm NAME              VIO input shared memory (default: /fay_capture_vio)\n"
              << "  --vocabulary PATH       ORB-SLAM3 ORBvoc.txt\n"
              << "  --settings PATH         ORB-SLAM3 fisheye stereo-inertial YAML\n"
              << "  --trajectory PATH       Live CSV pose output (default: /tmp/fay_orbslam3_trajectory.csv)\n"
              << "  --status-interval MS    Console status period (default: 1000)\n";
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto next = [&]() -> std::string {
            if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
            return argv[++index];
        };
        if (argument == "--shm") options.shm_name = next();
        else if (argument == "--vocabulary") options.vocabulary_path = next();
        else if (argument == "--settings") options.settings_path = next();
        else if (argument == "--trajectory") options.trajectory_path = next();
        else if (argument == "--status-interval") options.status_interval_ms = std::stoi(next());
        else if (argument == "-h" || argument == "--help") { usage(argv[0]); std::exit(EXIT_SUCCESS); }
        else throw std::runtime_error("unknown argument: " + argument);
    }
    if (options.vocabulary_path.empty() || options.settings_path.empty() ||
        options.status_interval_ms < 100) {
        throw std::runtime_error("--vocabulary, --settings, and a status interval of at least 100 ms are required");
    }
    return options;
}

constexpr std::int64_t kCameraToImuOffsetNs = -3'809'000LL;

double seconds_from_ns(std::int64_t timestamp_ns) {
    return static_cast<double>(timestamp_ns) * 1.0e-9;
}

void write_pose(std::ofstream& output, std::int64_t timestamp_ns, const Sophus::SE3f& t_c_w) {
    // TrackStereo returns T_c_w. The UI convention is T_w_c: left-camera pose in its initial world.
    const Sophus::SE3f t_w_c = t_c_w.inverse();
    const Eigen::Vector3f position = t_w_c.translation();
    const Eigen::Quaternionf orientation = t_w_c.unit_quaternion();
    output << timestamp_ns << ',' << std::setprecision(9) << position.x() << ',' << position.y()
           << ',' << position.z() << ',' << orientation.x() << ',' << orientation.y() << ','
           << orientation.z() << ',' << orientation.w() << '\n';
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);
        fay_capture::VioInputReader reader(options.shm_name);
        std::string error;
        if (!reader.open(error)) throw std::runtime_error(error + "; start fay_capture with --vio-shm first");
        if (reader.image_width() != 640U || reader.eye_height() != 400U) {
            throw std::runtime_error("ORB-SLAM3 adapter currently requires the factory 640x400 VIO stream");
        }
        if (!std::filesystem::is_regular_file(options.vocabulary_path) ||
            !std::filesystem::is_regular_file(options.settings_path)) {
            throw std::runtime_error("ORB-SLAM3 vocabulary or settings file does not exist");
        }

        ORB_SLAM3::System slam(options.vocabulary_path.string(), options.settings_path.string(),
                               ORB_SLAM3::System::IMU_STEREO, false);
        std::ofstream trajectory(options.trajectory_path, std::ios::out | std::ios::trunc);
        if (!trajectory.is_open()) throw std::runtime_error("cannot open trajectory output");
        trajectory << "timestamp_ns,px,py,pz,qx,qy,qz,qw\n";

        std::uint64_t frame_skipped = 0;
        std::uint64_t imu_skipped = 0;
        std::uint64_t frames_submitted = 0;
        std::uint64_t imu_submitted = 0;
        std::uint64_t imu_rejected_nonmonotonic = 0;
        std::uint64_t poses_written = 0;
        std::uint64_t tracking_exceptions = 0;
        std::int64_t last_submitted_imu_ns = std::numeric_limits<std::int64_t>::min();
        std::optional<fay_capture::ImuSample> pending_imu;
        auto last_status = std::chrono::steady_clock::now();

        while (!g_stop.load(std::memory_order_relaxed)) {
            fay_capture::VioInputFrame frame;
            if (!reader.read_next_frame(frame, frame_skipped)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            const std::int64_t frame_time_ns =
                static_cast<std::int64_t>(frame.metadata.sensor_timestamp_ns) + kCameraToImuOffsetNs;
            std::vector<ORB_SLAM3::IMU::Point> imu_measurements;
            for (;;) {
                fay_capture::ImuSample imu;
                if (pending_imu.has_value()) imu = *pending_imu;
                else if (!reader.read_next_imu(imu, imu_skipped)) break;
                const std::int64_t imu_time_ns = static_cast<std::int64_t>(imu.sensor_timestamp_ns);
                if (imu_time_ns > frame_time_ns) {
                    pending_imu = imu;
                    break;
                }
                pending_imu.reset();
                if (imu_time_ns <= last_submitted_imu_ns) {
                    ++imu_rejected_nonmonotonic;
                    continue;
                }
                imu_measurements.emplace_back(imu.acc[0], imu.acc[1], imu.acc[2], imu.gyro[0],
                                              imu.gyro[1], imu.gyro[2], seconds_from_ns(imu_time_ns));
                last_submitted_imu_ns = imu_time_ns;
                ++imu_submitted;
            }

            const std::size_t eye_bytes = static_cast<std::size_t>(reader.image_width()) * reader.eye_height();
            if (frame.pixels.size() != eye_bytes * 2U) continue;
            const cv::Mat left(static_cast<int>(reader.eye_height()), static_cast<int>(reader.image_width()),
                               CV_8UC1, frame.pixels.data());
            const cv::Mat right(static_cast<int>(reader.eye_height()), static_cast<int>(reader.image_width()),
                                CV_8UC1, frame.pixels.data() + eye_bytes);
            try {
                const Sophus::SE3f pose =
                    slam.TrackStereo(left, right, seconds_from_ns(frame_time_ns), imu_measurements);
                ++frames_submitted;
                if (slam.GetTrackingState() == 2) {
                    write_pose(trajectory, frame_time_ns, pose);
                    ++poses_written;
                }
            } catch (const cv::Exception& exception) {
                ++tracking_exceptions;
                std::cerr << "ORB-SLAM3 TrackStereo exception; resetting active tracking state: "
                          << exception.what() << '\n';
                slam.Reset();
                continue;
            }

            const auto now = std::chrono::steady_clock::now();
            if (now - last_status >= std::chrono::milliseconds(options.status_interval_ms)) {
                trajectory.flush();
                std::cerr << "ORB-SLAM3: frames=" << frames_submitted << " (skipped=" << frame_skipped
                          << ") imu=" << imu_submitted << " (ring-skipped=" << imu_skipped
                          << ", nonmonotonic=" << imu_rejected_nonmonotonic << ") poses=" << poses_written
                          << " state=" << slam.GetTrackingState()
                          << " exceptions=" << tracking_exceptions << '\n';
                last_status = now;
            }
        }
        slam.Shutdown();
        trajectory.flush();
        std::cerr << "ORB-SLAM3 stopped: frames=" << frames_submitted << ", imu=" << imu_submitted
                  << ", poses=" << poses_written << ", exceptions=" << tracking_exceptions << '\n';
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
