#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>

#include <cereal/archives/json.hpp>
#include <Eigen/Geometry>
#include <tbb/concurrent_queue.h>

#include <basalt/calibration/calibration.hpp>
#include <basalt/optical_flow/optical_flow.h>
#include <basalt/serialization/headers_serialization.h>
#include <basalt/utils/imu_types.h>
#include <basalt/vi_estimator/vio_estimator.h>

#include "fay_capture/vio_input_shm.hpp"
#include "fay_capture/vio_runtime_status.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) {
    g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string shm_name = "/fay_capture_vio";
    std::filesystem::path calibration_path;
    std::filesystem::path config_path;
    std::filesystem::path trajectory_path = "/tmp/fay_basalt_trajectory.csv";
    std::filesystem::path status_path = "/tmp/fay_basalt_status.json";
    bool append_trajectory = false;
    int status_interval_ms = 1000;
};

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " --calib PATH --config PATH [options]\n"
              << "  --shm NAME              VIO input shared memory (default: /fay_capture_vio)\n"
              << "  --calib PATH            Basalt KB4 calibration JSON\n"
              << "  --config PATH           Basalt VIO configuration JSON\n"
              << "  --trajectory PATH       Live CSV pose output (default: /tmp/fay_basalt_trajectory.csv)\n"
              << "  --append                Append poses instead of truncating the trajectory\n"
              << "  --status PATH           Live VIO timing JSON (default: /tmp/fay_basalt_status.json)\n"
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
        else if (argument == "--calib") options.calibration_path = next();
        else if (argument == "--config") options.config_path = next();
        else if (argument == "--trajectory") options.trajectory_path = next();
        else if (argument == "--status") options.status_path = next();
        else if (argument == "--append") options.append_trajectory = true;
        else if (argument == "--status-interval") options.status_interval_ms = std::stoi(next());
        else if (argument == "-h" || argument == "--help") { usage(argv[0]); std::exit(EXIT_SUCCESS); }
        else throw std::runtime_error("unknown argument: " + argument);
    }
    if (options.calibration_path.empty() || options.config_path.empty() || options.status_interval_ms < 100) {
        throw std::runtime_error("--calib, --config, and a status interval of at least 100 ms are required");
    }
    return options;
}

basalt::Calibration<double> load_calibration(const std::filesystem::path& path) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream.is_open()) throw std::runtime_error("cannot open calibration: " + path.string());
    basalt::Calibration<double> calibration;
    cereal::JSONInputArchive archive(stream);
    archive(calibration);
    if (calibration.intrinsics.size() != 2U || calibration.resolution.size() != 2U ||
        calibration.T_i_c.size() != 2U) {
        throw std::runtime_error("Basalt adapter requires exactly two calibrated cameras");
    }
    return calibration;
}

basalt::OpticalFlowInput::Ptr make_image(const fay_capture::VioInputFrame& frame,
                                         const basalt::Calibration<double>& calibration) {
    const std::uint32_t width = frame.metadata.width;
    if (width == 0U || frame.metadata.height != calibration.resolution[0][1] * 2 ||
        width != static_cast<std::uint32_t>(calibration.resolution[0][0]) ||
        frame.metadata.data_bytes != width * frame.metadata.height) {
        return nullptr;
    }
    auto output = std::make_shared<basalt::OpticalFlowInput>(2);
    output->t_ns = static_cast<std::int64_t>(frame.metadata.sensor_timestamp_ns) +
                   calibration.cam_time_offset_ns;
    const std::uint32_t eye_height = frame.metadata.height / 2U;
    for (std::uint32_t eye = 0; eye < 2U; ++eye) {
        auto image = std::make_shared<basalt::ManagedImage<std::uint16_t>>(
            static_cast<int>(width), static_cast<int>(eye_height));
        const auto* source = frame.pixels.data() + static_cast<std::size_t>(eye) * width * eye_height;
        for (std::size_t index = 0; index < static_cast<std::size_t>(width) * eye_height; ++index) {
            image->ptr[index] = static_cast<std::uint16_t>(source[index]) << 8U;
        }
        output->img_data[eye].img = std::move(image);
    }
    return output;
}

basalt::ImuData<double>::Ptr make_imu(const fay_capture::ImuSample& sample) {
    auto output = std::make_shared<basalt::ImuData<double>>();
    output->t_ns = static_cast<std::int64_t>(sample.sensor_timestamp_ns);
    for (int axis = 0; axis < 3; ++axis) {
        output->gyro[axis] = sample.gyro[static_cast<std::size_t>(axis)];
        output->accel[axis] = sample.acc[static_cast<std::size_t>(axis)];
    }
    return output;
}

void write_pose(std::ofstream& out, const basalt::PoseVelBiasState<double>& state) {
    const auto translation = state.T_w_i.translation();
    const auto quaternion = state.T_w_i.unit_quaternion();
    out << state.t_ns << ',' << std::setprecision(17) << translation.x() << ',' << translation.y()
        << ',' << translation.z() << ',' << quaternion.x() << ',' << quaternion.y() << ','
        << quaternion.z() << ',' << quaternion.w() << '\n';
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

        basalt::Calibration<double> calibration = load_calibration(options.calibration_path);
        if (reader.image_width() != static_cast<std::uint32_t>(calibration.resolution[0][0]) ||
            reader.eye_height() != static_cast<std::uint32_t>(calibration.resolution[0][1])) {
            throw std::runtime_error("VIO shared-memory image dimensions do not match Basalt calibration");
        }
        basalt::VioConfig config;
        config.load(options.config_path.string());
        auto optical_flow = basalt::OpticalFlowFactory::getOpticalFlow(config, calibration);
        optical_flow->start();
        auto vio = basalt::VioEstimatorFactory::getVioEstimator(
            config, calibration, basalt::constants::g, true, false);
        vio->initialize(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
        tbb::concurrent_bounded_queue<basalt::PoseVelBiasState<double>::Ptr> states;
        states.set_capacity(128);
        optical_flow->output_queue = &vio->vision_data_queue;
        vio->out_state_queue = &states;
        vio->opt_flow_state_queue = &optical_flow->input_state_queue;

        const auto trajectory_mode = std::ios::out |
            (options.append_trajectory ? std::ios::app : std::ios::trunc);
        std::ofstream trajectory(options.trajectory_path, trajectory_mode);
        if (!trajectory.is_open()) throw std::runtime_error("cannot open trajectory output");
        trajectory << "timestamp_ns,px,py,pz,qx,qy,qz,qw\n";
        std::uint64_t frame_skipped = 0;
        std::uint64_t imu_skipped = 0;
        std::uint64_t frames_submitted = 0;
        std::uint64_t imu_submitted = 0;
        std::uint64_t imu_rejected_nonmonotonic = 0;
        std::uint64_t poses_written = 0;
        double latest_latency_ms = 0.0;
        double average_latency_ms = 0.0;
        std::unordered_map<std::int64_t, std::chrono::steady_clock::time_point> submitted_at;
        auto last_status = std::chrono::steady_clock::now();

        std::optional<fay_capture::VioInputFrame> pending_frame;
        std::optional<fay_capture::ImuSample> pending_imu;
        std::int64_t first_frame_imu_start_ns = 0;
        std::int64_t last_submitted_imu_ns = std::numeric_limits<std::int64_t>::min();

        while (!g_stop.load(std::memory_order_relaxed) && !vio->finished.load()) {
            bool did_work = false;
            if (!pending_frame.has_value()) {
                fay_capture::VioInputFrame frame;
                if (reader.read_next_frame(frame, frame_skipped)) {
                    pending_frame = std::move(frame);
                    if (first_frame_imu_start_ns == 0) {
                        first_frame_imu_start_ns =
                            static_cast<std::int64_t>(pending_frame->metadata.sensor_timestamp_ns) +
                            calibration.cam_time_offset_ns - 200'000'000LL;
                    }
                    did_work = true;
                }
            }

            // Feed IMU only up to the next image time, then submit that image.
            // Feeding the entire IMU ring first would fill Basalt's bounded optical-flow
            // queue before it has an image to process and creates a startup deadlock.
            bool reached_frame_time = false;
            if (pending_frame.has_value()) {
                const std::int64_t image_time =
                    static_cast<std::int64_t>(pending_frame->metadata.sensor_timestamp_ns) +
                    calibration.cam_time_offset_ns;
                while (!g_stop.load(std::memory_order_relaxed)) {
                    fay_capture::ImuSample imu;
                    if (pending_imu.has_value()) {
                        imu = *pending_imu;
                    } else if (!reader.read_next_imu(imu, imu_skipped)) {
                        break;
                    }
                    const std::int64_t imu_time = static_cast<std::int64_t>(imu.sensor_timestamp_ns);
                    if (imu_time > image_time) {
                        pending_imu = imu;
                        reached_frame_time = true;
                        break;
                    }
                    pending_imu.reset();
                    if (imu_time <= last_submitted_imu_ns) {
                        ++imu_rejected_nonmonotonic;
                    } else if (imu_time >= first_frame_imu_start_ns) {
                        const auto data = make_imu(imu);
                        vio->imu_data_queue.push(data);
                        optical_flow->input_imu_queue.push(data);
                        ++imu_submitted;
                        last_submitted_imu_ns = imu_time;
                    }
                    did_work = true;
                }
                if (reached_frame_time) {
                    auto data = make_image(*pending_frame, calibration);
                    if (data != nullptr) {
                        optical_flow->input_img_queue.push(data);
                        submitted_at.emplace(data->t_ns, std::chrono::steady_clock::now());
                        ++frames_submitted;
                    }
                    pending_frame.reset();
                    did_work = true;
                }
            }
            basalt::PoseVelBiasState<double>::Ptr state;
            while (states.try_pop(state)) {
                if (state != nullptr) {
                    write_pose(trajectory, *state);
                    const auto submitted = submitted_at.find(state->t_ns);
                    if (submitted != submitted_at.end()) {
                        latest_latency_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - submitted->second).count();
                        average_latency_ms = poses_written == 0U ? latest_latency_ms
                            : 0.95 * average_latency_ms + 0.05 * latest_latency_ms;
                        submitted_at.erase(submitted);
                    }
                    ++poses_written;
                }
            }
            const auto now = std::chrono::steady_clock::now();
            if (now - last_status >= std::chrono::milliseconds(options.status_interval_ms)) {
                trajectory.flush();
                fay_capture::write_vio_runtime_status(options.status_path, {
                    "Basalt", frames_submitted, poses_written, frame_skipped,
                    latest_latency_ms, average_latency_ms});
                std::cerr << "Basalt: frames=" << frames_submitted << " (skipped=" << frame_skipped
                          << ") imu=" << imu_submitted << " (ring-skipped=" << imu_skipped
                          << ", nonmonotonic=" << imu_rejected_nonmonotonic << ") poses="
                          << poses_written << " queues(img/imu/vio)=" << optical_flow->input_img_queue.size()
                          << '/' << vio->imu_data_queue.size() << '/' << vio->vision_data_queue.size() << '\n';
                last_status = now;
            }
            if (!did_work) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        vio->imu_data_queue.push(nullptr);
        optical_flow->input_imu_queue.push(nullptr);
        optical_flow->input_img_queue.push(nullptr);
        vio->maybe_join();
        trajectory.flush();
        fay_capture::write_vio_runtime_status(options.status_path, {
            "Basalt", frames_submitted, poses_written, frame_skipped,
            latest_latency_ms, average_latency_ms});
        std::cerr << "Basalt stopped: frames=" << frames_submitted << ", imu=" << imu_submitted
                  << ", poses=" << poses_written << '\n';
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
