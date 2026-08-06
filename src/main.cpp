#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "fay_capture/capture_service.hpp"
#include "fay_capture/control_server.hpp"

namespace {

std::atomic<bool> g_stop_requested{false};

void signal_handler(int) {
    g_stop_requested.store(true, std::memory_order_relaxed);
}

struct CliOptions {
    fay_capture::CaptureOptions capture;
    double duration_seconds = 0.0;
    double status_interval_seconds = 1.0;
    double minimum_free_gib = 2.0;
};

fay_capture::CaptureMode parse_mode(const std::string& value) {
    if (value == "preview") {
        return fay_capture::CaptureMode::Preview;
    }
    if (value == "raw") {
        return fay_capture::CaptureMode::Raw;
    }
    if (value == "ffv1") {
        return fay_capture::CaptureMode::Ffv1;
    }
    if (value == "h265" || value == "mpp") {
        return fay_capture::CaptureMode::Mpp;
    }
    throw std::runtime_error("--mode must be preview, raw, ffv1, or h265");
}

fay_capture::H265Backend parse_h265_backend(const std::string& value) {
    if (value == "auto") return fay_capture::H265Backend::Auto;
    if (value == "mpp") return fay_capture::H265Backend::RockchipMpp;
    if (value == "ffmpeg") return fay_capture::H265Backend::Ffmpeg;
    throw std::runtime_error("--h265-backend must be auto, mpp, or ffmpeg");
}

const char* mode_name(fay_capture::CaptureMode mode) {
    switch (mode) {
        case fay_capture::CaptureMode::Preview: return "preview-only";
        case fay_capture::CaptureMode::Raw: return "raw recording";
        case fay_capture::CaptureMode::Ffv1: return "FFV1 recording";
        case fay_capture::CaptureMode::Mpp: return "H.265 recording";
    }
    return "unknown";
}

const char* mode_token(fay_capture::CaptureMode mode) {
    switch (mode) {
        case fay_capture::CaptureMode::Preview: return "preview";
        case fay_capture::CaptureMode::Raw: return "raw";
        case fay_capture::CaptureMode::Ffv1: return "ffv1";
        case fay_capture::CaptureMode::Mpp: return "h265";
    }
    return "unknown";
}

void print_usage(const char* executable) {
    std::cout
        << "Usage: " << executable << " --config PATH [options]\n\n"
        << "Options:\n"
        << "  --mode MODE               Initial mode: preview, raw, ffv1, or h265\n"
        << "  --record-mode MODE        Web start-recording mode (default: h265)\n"
        << "  --output PATH             Recording root (default: ./recordings)\n"
        << "  --duration SECONDS        Stop automatically; 0 means until SIGINT\n"
        << "  --frame-pool COUNT        Preallocated image slots (default: 12)\n"
        << "  --max-frame-mib MIB       Capacity of each slot (default: 8)\n"
        << "  --imu-queue COUNT         IMU ring capacity (default: 65536)\n"
        << "  --preview-shm NAME        Publish latest frame to POSIX shared memory\n"
        << "  --control-socket PATH     Local control socket (default: /tmp/fay_capture_control.sock)\n"
        << "  --preview-fps FPS         Shared-memory publishing cap (default: 10)\n"
        << "  --vio-shm NAME            Publish 640x400-per-eye frames and IMU for VIO\n"
        << "  --vio-frame-slots COUNT   VIO image ring size (default: 12)\n"
        << "  --vio-imu-slots COUNT     VIO IMU ring size (default: 8192)\n"
        << "  --status-interval SEC     Console statistics interval (default: 1)\n"
        << "  --data-sync-interval SEC  fdatasync interval; 0 means shutdown only\n"
        << "  --min-free-gib GIB        Stop raw/ffv1 recording below this free space (default: 2)\n"
        << "  --video-fps FPS           Container/encoder frame rate (default: 25)\n"
        << "  --h265-backend NAME       auto, mpp, or ffmpeg (default: auto)\n"
        << "  --h265-quality VALUE      MPP QP / libx265 CRF 0-51 (default: 18)\n"
        << "  --mpp-qp VALUE            Deprecated alias for --h265-quality\n"
        << "  -h, --help                Show this help\n";
}

CliOptions parse_cli(int argc, char** argv) {
    CliOptions options;
    bool has_config = false;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        const auto require_value = [&]() -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error("missing value for " + argument);
            }
            return argv[++i];
        };
        if (argument == "--config") {
            options.capture.config_path = require_value();
            has_config = true;
        } else if (argument == "--output") {
            options.capture.output_root = require_value();
        } else if (argument == "--mode") {
            options.capture.mode = parse_mode(require_value());
        } else if (argument == "--record-mode") {
            options.capture.recording_mode = parse_mode(require_value());
        } else if (argument == "--control-socket") {
            options.capture.control_socket = require_value();
        } else if (argument == "--duration") {
            options.duration_seconds = std::stod(require_value());
        } else if (argument == "--frame-pool") {
            options.capture.frame_pool_slots = std::stoull(require_value());
        } else if (argument == "--max-frame-mib") {
            options.capture.max_frame_bytes =
                std::stoull(require_value()) * 1024ULL * 1024ULL;
        } else if (argument == "--imu-queue") {
            options.capture.imu_queue_capacity = std::stoull(require_value());
        } else if (argument == "--preview-shm") {
            options.capture.preview_shm_name = require_value();
        } else if (argument == "--preview-fps") {
            options.capture.preview_fps = std::stod(require_value());
        } else if (argument == "--vio-shm") {
            options.capture.vio_shm_name = require_value();
        } else if (argument == "--vio-frame-slots") {
            options.capture.vio_frame_slots = static_cast<std::uint32_t>(std::stoul(require_value()));
        } else if (argument == "--vio-imu-slots") {
            options.capture.vio_imu_slots = static_cast<std::uint32_t>(std::stoul(require_value()));
        } else if (argument == "--status-interval") {
            options.status_interval_seconds = std::stod(require_value());
        } else if (argument == "--data-sync-interval") {
            options.capture.data_sync_interval_seconds = std::stod(require_value());
        } else if (argument == "--min-free-gib") {
            options.minimum_free_gib = std::stod(require_value());
        } else if (argument == "--video-fps") {
            options.capture.video_frame_rate = std::stod(require_value());
        } else if (argument == "--h265-backend") {
            options.capture.h265_backend = parse_h265_backend(require_value());
        } else if (argument == "--h265-quality" || argument == "--mpp-qp") {
            options.capture.mpp_fixed_qp = static_cast<std::uint32_t>(std::stoul(require_value()));
        } else if (argument == "-h" || argument == "--help") {
            print_usage(argv[0]);
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::runtime_error("unknown argument: " + argument);
        }
    }
    if (!has_config) {
        throw std::runtime_error("--config is required");
    }
    if (options.duration_seconds < 0.0 || options.status_interval_seconds <= 0.0 ||
        options.capture.data_sync_interval_seconds < 0.0 || options.capture.preview_fps < 0.0 ||
        options.minimum_free_gib < 0.0 || options.capture.video_frame_rate <= 0.0 ||
        options.capture.vio_frame_slots < 2U ||
        options.capture.vio_imu_slots < 2U || options.capture.mpp_fixed_qp > 51U) {
        throw std::runtime_error("time values must be non-negative (status interval > 0)");
    }
    return options;
}

std::string json_escape(const std::string& input) {
    std::ostringstream out;
    for (const char value : input) {
        if (value == '\\') out << "\\\\";
        else if (value == '"') out << "\\\"";
        else if (value == '\n') out << "\\n";
        else if (value == '\r') out << "\\r";
        else out << value;
    }
    return out.str();
}

std::string control_status(const fay_capture::CaptureService& service) {
    const auto snapshot = service.stats();
    const auto& pipeline = snapshot.pipeline;
    const auto& recorder = snapshot.recorder;
    std::ostringstream out;
    out << "{\"ok\":true,\"running\":" << (service.running() ? "true" : "false")
        << ",\"recording\":" << (service.recording() ? "true" : "false")
        << ",\"healthy\":" << (service.healthy() ? "true" : "false")
        << ",\"session\":\"" << json_escape(service.session_directory().string()) << "\""
        << ",\"images_received\":" << pipeline.images_received
        << ",\"images_written\":" << recorder.images_written
        << ",\"imu_received\":" << pipeline.imu_received
        << ",\"imu_written\":" << recorder.imu_written
        << ",\"image_drops\":" << pipeline.images_dropped_no_slot +
               pipeline.images_dropped_invalid + pipeline.images_dropped_oversize
        << ",\"imu_drops\":" << pipeline.imu_dropped_queue_full
        << ",\"timestamp_regressions\":{\"image\":" << recorder.image_timestamp_regressions
        << ",\"imu\":" << recorder.imu_timestamp_regressions << "}"
        << ",\"video_frames_encoded\":" << recorder.video_frames_encoded
        << ",\"video_frames_dropped\":" << recorder.video_frames_dropped << "}\n";
    return out.str();
}

std::string control_command(const std::string& request, fay_capture::CaptureService& service,
                            fay_capture::CaptureMode default_recording_mode) {
    std::istringstream input(request);
    std::string command;
    input >> command;
    try {
        if (command == "status") {
            return control_status(service);
        }
        if (command == "start_recording") {
            std::string mode_name;
            input >> mode_name;
            if (mode_name.empty()) mode_name = mode_token(default_recording_mode);
            std::string error;
            if (!service.start_recording(parse_mode(mode_name), error)) {
                return "{\"ok\":false,\"error\":\"" + json_escape(error) + "\"}\n";
            }
            return control_status(service);
        }
        if (command == "stop_recording") {
            service.stop_recording();
            return control_status(service);
        }
        if (command == "shutdown") {
            g_stop_requested.store(true, std::memory_order_relaxed);
            return "{\"ok\":true,\"shutdown\":true}\n";
        }
        return "{\"ok\":false,\"error\":\"unknown command\"}\n";
    } catch (const std::exception& exception) {
        return "{\"ok\":false,\"error\":\"" + json_escape(exception.what()) + "\"}\n";
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const CliOptions options = parse_cli(argc, argv);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);

        fay_capture::CaptureService service(options.capture);
        std::string error;
        if (!service.start(error)) {
            std::cerr << "Failed to start capture: " << error << '\n';
            return EXIT_FAILURE;
        }
        fay_capture::ControlServer control(options.capture.control_socket);
        if (!control.open(error)) {
            std::cerr << "Failed to open control socket: " << error << '\n';
            service.stop();
            return EXIT_FAILURE;
        }

        std::cout << "Mode: " << mode_name(options.capture.mode) << '\n';
        if (options.capture.mode == fay_capture::CaptureMode::Preview) {
            std::cout << "Preview-only: no image, IMU, or index files will be written.\n";
        } else {
            std::cout << "Recording to: " << service.session_directory() << '\n';
        }
        if (!options.capture.control_socket.empty()) {
            std::cout << "Control socket: " << options.capture.control_socket << '\n';
        }
        std::cout << "Press Ctrl+C to stop cleanly.\n";
        const auto started = std::chrono::steady_clock::now();
        auto last_report = started;
        auto previous_report = started;
        std::uint64_t previous_images = 0;
        std::uint64_t previous_imu = 0;

        while (!g_stop_requested.load(std::memory_order_relaxed) && service.healthy()) {
            control.poll([&service, &options](const std::string& request) {
                return control_command(request, service, options.capture.recording_mode);
            });
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            const auto now = std::chrono::steady_clock::now();
            const double elapsed = std::chrono::duration<double>(now - started).count();
            if (options.duration_seconds > 0.0 && elapsed >= options.duration_seconds) {
                break;
            }
            if (std::chrono::duration<double>(now - last_report).count() >=
                options.status_interval_seconds) {
                const auto stats = service.stats();
                const double report_dt = std::chrono::duration<double>(now - previous_report).count();
                const double image_fps = report_dt > 0.0
                                             ? static_cast<double>(stats.recorder.images_written -
                                                                   previous_images) /
                                                   report_dt
                                             : 0.0;
                const double imu_hz = report_dt > 0.0
                                          ? static_cast<double>(stats.recorder.imu_written -
                                                                previous_imu) /
                                                report_dt
                                          : 0.0;
                std::cout << std::fixed << std::setprecision(1) << "t=" << elapsed
                          << "s image=" << stats.recorder.images_written << " (" << image_fps
                          << " fps, drop="
                          << stats.pipeline.images_dropped_no_slot +
                                 stats.pipeline.images_dropped_invalid +
                                 stats.pipeline.images_dropped_oversize
                          << ", q=" << stats.pipeline.ready_frames << ") imu="
                          << stats.recorder.imu_written << " (" << imu_hz << " Hz, drop="
                          << stats.pipeline.imu_dropped_queue_full << ", q="
                          << stats.pipeline.queued_imu << ")\n";
                previous_images = stats.recorder.images_written;
                previous_imu = stats.recorder.imu_written;
                previous_report = now;
                last_report = now;
                if (options.capture.mode != fay_capture::CaptureMode::Preview) {
                    const auto free_bytes = std::filesystem::space(service.session_directory()).available;
                    const double free_gib = static_cast<double>(free_bytes) /
                                            (1024.0 * 1024.0 * 1024.0);
                    std::cout << "storage_free=" << std::setprecision(2) << free_gib << " GiB\n";
                    if (free_gib < options.minimum_free_gib) {
                        std::cerr << "Stopping: free space is below --min-free-gib threshold.\n";
                        break;
                    }
                }
            }
        }

        service.stop();
        const auto stats = service.stats();
        std::cout << "Stopped. images=" << stats.recorder.images_written
                  << ", imu=" << stats.recorder.imu_written
                  << ", image_drops="
                  << stats.pipeline.images_dropped_no_slot +
                         stats.pipeline.images_dropped_invalid +
                         stats.pipeline.images_dropped_oversize
                  << ", imu_drops=" << stats.pipeline.imu_dropped_queue_full
                  << ", timestamp_regressions(image/imu)="
                  << stats.recorder.image_timestamp_regressions << '/'
                  << stats.recorder.imu_timestamp_regressions
                  << ", sdk_sequence_gaps=" << stats.recorder.image_sdk_sequence_gaps
                  << ", sensor_gap_events=" << stats.recorder.image_timestamp_gap_events
                  << ", estimated_sensor_frames_missing="
                  << stats.recorder.estimated_sensor_frames_missing << '\n';
        return stats.recorder.healthy ? EXIT_SUCCESS : EXIT_FAILURE;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }
}
