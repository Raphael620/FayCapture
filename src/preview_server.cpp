#include <arpa/inet.h>
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "fay_capture/preview_shm.hpp"
#include "fay_capture/stereo_rectifier.hpp"
#include "fay_capture/vio_input_shm.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) {
    g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string shm_name = "/fay_capture_preview";
    int port = 8080;
    int fps = 10;
    int jpeg_quality = 80;
    int max_width = 1600;
    std::filesystem::path trajectory_path = "/tmp/fay_orbslam3_trajectory.csv";
    std::filesystem::path vio_status_path;
    std::string imu_shm_name = "/fay_capture_vio";
    std::filesystem::path hands_path;
    std::filesystem::path hand_status_path;
    std::filesystem::path calibration_path;
    bool rectify_preview = false;
    std::string ui_mode = "landscape";
    std::string control_socket = "/tmp/fay_capture_control.sock";
    std::string algorithm_control_socket = "/tmp/fay_algorithm_control.sock";
};

struct CacheStatus {
    bool has_frame = false;
    std::uint64_t stream_sequence = 0;
    std::uint64_t published_monotonic_ns = 0;
    std::uint64_t sensor_timestamp_ns = 0;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t channels = 0;
    double source_fps = 0.0;
    bool rectified = false;
};

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " [options]\n"
              << "  --shm NAME       POSIX shared-memory name (default: /fay_capture_preview)\n"
              << "  --port PORT      HTTP port (default: 8080)\n"
              << "  --fps FPS        MJPEG encoding cap (default: 10)\n"
              << "  --quality 1-100  JPEG quality (default: 80)\n"
              << "  --max-width PX   Max side-by-side preview width (default: 1600)\n"
              << "  --trajectory P   VIO live trajectory CSV (default: /tmp/fay_orbslam3_trajectory.csv)\n"
              << "  --vio-status P   VIO timing JSON (optional)\n"
              << "  --imu-shm NAME   IMU shared memory (default: /fay_capture_vio)\n"
              << "  --hands P        Live Hand JSONL/status file (optional)\n"
              << "  --hand-status P  Hand status JSON (optional)\n"
              << "  --calib P        Factory calibration for sensor frames/metadata (optional)\n"
              << "  --rectify-preview  Rectify the browser stream (default: source fisheye)\n"
              << "  --ui-mode MODE     Layout mode: portrait or landscape\n"
              << "  --control-socket P  Capture control socket (optional)\n"
              << "  --algorithm-socket P  VIO/Hand supervisor socket (optional)\n";
}

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto next = [&]() -> std::string {
            if (index + 1 >= argc) {
                throw std::runtime_error("missing value for " + argument);
            }
            return argv[++index];
        };
        if (argument == "--shm") {
            options.shm_name = next();
        } else if (argument == "--port") {
            options.port = std::stoi(next());
        } else if (argument == "--fps") {
            options.fps = std::stoi(next());
        } else if (argument == "--quality") {
            options.jpeg_quality = std::stoi(next());
        } else if (argument == "--max-width") {
            options.max_width = std::stoi(next());
        } else if (argument == "--trajectory") {
            options.trajectory_path = next();
        } else if (argument == "--vio-status") {
            options.vio_status_path = next();
        } else if (argument == "--imu-shm") {
            options.imu_shm_name = next();
        } else if (argument == "--hands") {
            options.hands_path = next();
        } else if (argument == "--hand-status") {
            options.hand_status_path = next();
        } else if (argument == "--calib") {
            options.calibration_path = next();
        } else if (argument == "--rectify-preview") {
            options.rectify_preview = true;
        } else if (argument == "--ui-mode") {
            options.ui_mode = next();
        } else if (argument == "--control-socket") {
            options.control_socket = next();
        } else if (argument == "--algorithm-socket") {
            options.algorithm_control_socket = next();
        } else if (argument == "-h" || argument == "--help") {
            usage(argv[0]);
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::runtime_error("unknown argument: " + argument);
        }
    }
    if (options.port < 1 || options.port > 65535 || options.fps < 1 ||
        options.jpeg_quality < 1 || options.jpeg_quality > 100 || options.max_width < 1) {
        throw std::runtime_error("invalid preview option value");
    }
    if (options.ui_mode != "portrait" && options.ui_mode != "landscape") {
        throw std::runtime_error("--ui-mode must be portrait or landscape");
    }
    return options;
}

class JpegCache {
public:
    JpegCache(fay_capture::PreviewReader& reader, const Options& options,
              std::shared_ptr<fay_capture::StereoRectifier> rectifier)
        : reader_(reader), options_(options), rectifier_(std::move(rectifier)) {}

    ~JpegCache() {
        stop();
    }

    void start() {
        worker_ = std::thread(&JpegCache::run, this);
    }

    void stop() {
        running_.store(false, std::memory_order_release);
        cv_.notify_all();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    bool wait_for_next(std::uint64_t& observed_generation, std::vector<std::uint8_t>& jpeg) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, std::chrono::seconds(3), [this, &observed_generation] {
            return !running_.load(std::memory_order_acquire) ||
                   generation_ != observed_generation;
        });
        if (generation_ == observed_generation || jpeg_.empty()) {
            return false;
        }
        observed_generation = generation_;
        jpeg = jpeg_;
        return true;
    }

    [[nodiscard]] CacheStatus status() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return CacheStatus{!jpeg_.empty(), stream_sequence_, published_monotonic_ns_,
                           sensor_timestamp_ns_, width_, height_, channels_, source_fps_,
                           rectified_};
    }

private:
    void run() {
        fay_capture::PreviewFrame frame;
        std::uint64_t last_sequence = UINT64_MAX;
        const auto interval = std::chrono::milliseconds(1000 / options_.fps);
        while (running_.load(std::memory_order_acquire) && !g_stop.load()) {
            const auto deadline = std::chrono::steady_clock::now() + interval;
            if (reader_.read_latest(frame) && frame.metadata.stream_sequence != last_sequence &&
                frame.metadata.width > 0U && frame.metadata.height >= 2U &&
                frame.metadata.channels >= 1U) {
                const int type = frame.metadata.channels == 1U ? CV_8UC1 : CV_8UC3;
                cv::Mat stacked(static_cast<int>(frame.metadata.height),
                                static_cast<int>(frame.metadata.width), type, frame.pixels.data(),
                                static_cast<std::size_t>(frame.metadata.step));
                const int eye_height = stacked.rows / 2;
                cv::Mat top = stacked.rowRange(0, eye_height);
                cv::Mat bottom = stacked.rowRange(eye_height, eye_height * 2);
                const int target_eye_width =
                    std::min(top.cols, std::max(1, options_.max_width / 2));
                const double preview_scale = static_cast<double>(target_eye_width) /
                                             static_cast<double>(top.cols);
                const int target_eye_height = std::max(
                    1, static_cast<int>(std::lround(top.rows * preview_scale)));
                const cv::Size preview_size{target_eye_width, target_eye_height};
                cv::Mat resized_top;
                cv::Mat resized_bottom;
                if (top.size() != preview_size) {
                    cv::resize(top, resized_top, preview_size, 0.0, 0.0, cv::INTER_AREA);
                    cv::resize(bottom, resized_bottom, preview_size, 0.0, 0.0,
                               cv::INTER_AREA);
                    top = resized_top;
                    bottom = resized_bottom;
                }
                cv::Mat rectified_top;
                cv::Mat rectified_bottom;
                bool frame_rectified = false;
                if (rectifier_ != nullptr) {
                    std::string rectification_error;
                    if (!rectifier_->ready() &&
                        !rectifier_->prepare({top.cols, top.rows}, rectification_error)) {
                        if (!rectification_failed_) {
                            std::cerr << "Rectified preview disabled: " << rectification_error << '\n';
                            rectification_failed_ = true;
                        }
                    } else if (rectifier_->rectify(top, bottom, rectified_top,
                                                    rectified_bottom, rectification_error)) {
                        frame_rectified = true;
                    } else if (!rectification_failed_) {
                        std::cerr << "Rectified preview disabled: " << rectification_error << '\n';
                        rectification_failed_ = true;
                    }
                }
                if (frame_rectified) {
                    top = rectified_top;
                    bottom = rectified_bottom;
                }
                cv::Mat side_by_side;
                cv::hconcat(top, bottom, side_by_side);
                std::vector<std::uint8_t> encoded;
                const std::vector<int> parameters{cv::IMWRITE_JPEG_QUALITY,
                                                  options_.jpeg_quality};
                if (cv::imencode(".jpg", side_by_side, encoded, parameters)) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    jpeg_ = std::move(encoded);
                    ++generation_;
                    stream_sequence_ = frame.metadata.stream_sequence;
                    published_monotonic_ns_ = frame.published_monotonic_ns;
                    sensor_timestamp_ns_ = frame.metadata.sensor_timestamp_ns;
                    width_ = frame.metadata.width;
                    height_ = frame.metadata.height;
                    channels_ = frame.metadata.channels;
                    rectified_ = frame_rectified;
                    if (last_sensor_timestamp_ns_ != 0U &&
                        frame.metadata.stream_sequence > last_sequence &&
                        frame.metadata.sensor_timestamp_ns > last_sensor_timestamp_ns_) {
                        const double dt = static_cast<double>(
                            frame.metadata.sensor_timestamp_ns - last_sensor_timestamp_ns_) / 1e9;
                        if (dt > 0.0) {
                            const double measured_fps =
                                static_cast<double>(frame.metadata.stream_sequence - last_sequence) / dt;
                            source_fps_ = source_fps_ == 0.0
                                ? measured_fps : 0.9 * source_fps_ + 0.1 * measured_fps;
                        }
                    }
                    last_sensor_timestamp_ns_ = frame.metadata.sensor_timestamp_ns;
                    last_sequence = frame.metadata.stream_sequence;
                    cv_.notify_all();
                }
            }
            std::this_thread::sleep_until(deadline);
        }
    }

    fay_capture::PreviewReader& reader_;
    Options options_;
    std::atomic<bool> running_{true};
    std::thread worker_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<std::uint8_t> jpeg_;
    std::uint64_t generation_ = 0;
    std::uint64_t stream_sequence_ = 0;
    std::uint64_t published_monotonic_ns_ = 0;
    std::uint64_t sensor_timestamp_ns_ = 0;
    std::uint64_t last_sensor_timestamp_ns_ = 0;
    std::uint32_t width_ = 0;
    std::uint32_t height_ = 0;
    std::uint32_t channels_ = 0;
    double source_fps_ = 0.0;
    bool rectified_ = false;
    bool rectification_failed_ = false;
    std::shared_ptr<fay_capture::StereoRectifier> rectifier_;
};

bool send_all(int socket_fd, const void* data, std::size_t bytes) {
    const auto* current = static_cast<const std::uint8_t*>(data);
    while (bytes > 0U) {
        const ssize_t sent = ::send(socket_fd, current, bytes, MSG_NOSIGNAL);
        if (sent <= 0) {
            return false;
        }
        current += static_cast<std::size_t>(sent);
        bytes -= static_cast<std::size_t>(sent);
    }
    return true;
}

bool send_text(int socket_fd, const std::string& text) {
    return send_all(socket_fd, text.data(), text.size());
}

std::string read_live_json(const std::filesystem::path& path, std::streamoff max_bytes) {
    if (path.empty()) return "{\"available\":false}";
    std::error_code error;
    const auto bytes = std::filesystem::file_size(path, error);
    if (error || bytes == 0U || bytes > static_cast<std::uintmax_t>(max_bytes)) {
        return "{\"available\":false}";
    }
    std::ifstream input(path, std::ios::binary);
    std::string payload(static_cast<std::size_t>(bytes), '\0');
    if (!input.read(payload.data(), static_cast<std::streamsize>(payload.size()))) {
        return "{\"available\":false}";
    }
    const std::size_t line_start = payload.find_last_of("\r\n");
    if (line_start != std::string::npos && line_start + 1U < payload.size()) {
        payload.erase(0, line_start + 1U);
    }
    while (!payload.empty() && (payload.back() == '\r' || payload.back() == '\n')) {
        payload.pop_back();
    }
    if (payload.size() < 2U || payload.front() != '{' || payload.back() != '}') {
        return "{\"available\":false}";
    }
    return payload;
}

std::string read_last_json_line(const std::filesystem::path& path) {
    if (path.empty()) return "{\"available\":false}";
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) return "{\"available\":false}";
    input.seekg(0, std::ios::end);
    const std::streamoff size = input.tellg();
    constexpr std::streamoff kTailBytes = 256 * 1024;
    const std::streamoff start = std::max<std::streamoff>(0, size - kTailBytes);
    input.seekg(start, std::ios::beg);
    std::string line;
    if (start != 0) std::getline(input, line);
    std::string last;
    while (std::getline(input, line)) {
        if (!line.empty()) last = line;
    }
    if (last.size() < 2U || last.front() != '{' || last.back() != '}') {
        return "{\"available\":false}";
    }
    return last;
}

std::string control_request(const std::string& socket_path, const std::string& command,
                            int timeout_ms = 500) {
    if (socket_path.empty()) return "{\"ok\":false,\"error\":\"control disabled\"}";
    const int socket_fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (socket_fd < 0) {
        return "{\"ok\":false,\"error\":\"cannot create control client\"}";
    }
    timeval timeout{timeout_ms / 1000, (timeout_ms % 1000) * 1000};
    (void)::setsockopt(socket_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    (void)::setsockopt(socket_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (socket_path.size() >= sizeof(address.sun_path)) {
        (void)::close(socket_fd);
        return "{\"ok\":false,\"error\":\"control path too long\"}";
    }
    std::strncpy(address.sun_path, socket_path.c_str(), sizeof(address.sun_path) - 1U);
    if (::connect(socket_fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
        const std::string result = "{\"ok\":false,\"error\":\"capture control unavailable\"}";
        (void)::close(socket_fd);
        return result;
    }
    if (!send_text(socket_fd, command + "\n")) {
        (void)::close(socket_fd);
        return "{\"ok\":false,\"error\":\"control request failed\"}";
    }
    (void)::shutdown(socket_fd, SHUT_WR);
    std::string response;
    char buffer[4096]{};
    while (response.size() < 65536U) {
        const ssize_t bytes = ::recv(socket_fd, buffer, sizeof(buffer), 0);
        if (bytes <= 0) break;
        response.append(buffer, static_cast<std::size_t>(bytes));
        if (response.find('\n') != std::string::npos) break;
    }
    (void)::close(socket_fd);
    return response.empty() ? "{\"ok\":false,\"error\":\"empty control response\"}" : response;
}

std::string json_string_field(const std::string& json, const std::string& name) {
    const std::string marker = "\"" + name + "\":\"";
    const std::size_t start = json.find(marker);
    if (start == std::string::npos) return {};
    const std::size_t value_start = start + marker.size();
    const std::size_t value_end = json.find('"', value_start);
    return value_end == std::string::npos ? std::string{} :
                                            json.substr(value_start, value_end - value_start);
}

struct ImuSnapshot {
    bool available = false;
    std::uint64_t timestamp_ns = 0;
    std::uint64_t host_monotonic_ns = 0;
    std::array<double, 3> gyro{};
    std::array<double, 3> accel{};
    std::array<double, 3> rpy{};
    double rate_hz = 0.0;
    std::uint64_t skipped = 0;
};

class ImuMonitor {
public:
    explicit ImuMonitor(std::string shm_name) : shm_name_(std::move(shm_name)) {}

    ~ImuMonitor() {
        stop();
    }

    void start() {
        running_.store(true, std::memory_order_release);
        worker_ = std::thread(&ImuMonitor::run, this);
    }

    void stop() {
        running_.store(false, std::memory_order_release);
        if (worker_.joinable()) worker_.join();
    }

    [[nodiscard]] ImuSnapshot snapshot() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return snapshot_;
    }

private:
    void run() {
        std::unique_ptr<fay_capture::VioInputReader> reader;
        while (running_.load(std::memory_order_acquire) && !g_stop.load()) {
            if (!reader) {
                auto candidate = std::make_unique<fay_capture::VioInputReader>(shm_name_);
                std::string error;
                if (!candidate->open(error)) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    continue;
                }
                reader = std::move(candidate);
            }
            fay_capture::ImuSample sample;
            std::uint64_t skipped = 0;
            if (!reader->read_next_imu(sample, skipped)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            update(sample, skipped);
        }
    }

    void update(const fay_capture::ImuSample& sample, std::uint64_t skipped) {
        std::lock_guard<std::mutex> lock(mutex_);
        double dt = 0.001;
        if (snapshot_.timestamp_ns != 0U && sample.sensor_timestamp_ns > snapshot_.timestamp_ns) {
            dt = std::clamp(static_cast<double>(sample.sensor_timestamp_ns -
                                                snapshot_.timestamp_ns) / 1e9,
                            0.0001, 0.05);
            const double measured_rate = 1.0 / dt;
            snapshot_.rate_hz = snapshot_.rate_hz == 0.0
                ? measured_rate : 0.95 * snapshot_.rate_hz + 0.05 * measured_rate;
        }
        snapshot_.rpy[0] += sample.gyro[0] * dt;
        snapshot_.rpy[1] += sample.gyro[1] * dt;
        snapshot_.rpy[2] += sample.gyro[2] * dt;
        const double accel_norm = std::hypot(
            std::hypot(sample.acc[0], sample.acc[1]), sample.acc[2]);
        if (accel_norm > 1.0 && accel_norm < 20.0) {
            const double measured_roll = std::atan2(sample.acc[1], sample.acc[2]);
            const double measured_pitch = std::atan2(
                -sample.acc[0], std::hypot(sample.acc[1], sample.acc[2]));
            const double correction = 1.0 - std::exp(-dt / 0.35);
            snapshot_.rpy[0] = (1.0 - correction) * snapshot_.rpy[0] +
                               correction * measured_roll;
            snapshot_.rpy[1] = (1.0 - correction) * snapshot_.rpy[1] +
                               correction * measured_pitch;
        }
        snapshot_.available = true;
        snapshot_.timestamp_ns = sample.sensor_timestamp_ns;
        snapshot_.host_monotonic_ns = sample.host_monotonic_ns;
        std::copy(std::begin(sample.gyro), std::end(sample.gyro), snapshot_.gyro.begin());
        std::copy(std::begin(sample.acc), std::end(sample.acc), snapshot_.accel.begin());
        snapshot_.skipped += skipped;
    }

    std::string shm_name_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    mutable std::mutex mutex_;
    ImuSnapshot snapshot_;
};

std::string imu_json(const ImuSnapshot& snapshot) {
    std::ostringstream out;
    out << std::setprecision(10) << "{\"available\":"
        << (snapshot.available ? "true" : "false")
        << ",\"timestamp_ns\":" << snapshot.timestamp_ns
        << ",\"host_monotonic_ns\":" << snapshot.host_monotonic_ns
        << ",\"rate_hz\":" << snapshot.rate_hz
        << ",\"skipped\":" << snapshot.skipped
        << ",\"gyro\":[" << snapshot.gyro[0] << ',' << snapshot.gyro[1] << ','
        << snapshot.gyro[2] << "]"
        << ",\"accel\":[" << snapshot.accel[0] << ',' << snapshot.accel[1] << ','
        << snapshot.accel[2] << "]"
        << ",\"rpy\":[" << snapshot.rpy[0] << ',' << snapshot.rpy[1] << ','
        << snapshot.rpy[2] << "]}";
    return out.str();
}

std::string health_json(const CacheStatus& status, const ImuSnapshot& imu) {
    const std::uint64_t now = fay_capture::monotonic_now_ns();
    const bool live = status.has_frame && status.published_monotonic_ns <= now &&
                      now - status.published_monotonic_ns <= 1'500'000'000ULL;
    std::ostringstream body;
    body << std::setprecision(8) << "{\"live\":" << (live ? "true" : "false")
         << ",\"has_frame\":" << (status.has_frame ? "true" : "false")
         << ",\"stream_sequence\":" << status.stream_sequence
         << ",\"sensor_timestamp_ns\":" << status.sensor_timestamp_ns
         << ",\"age_ms\":"
         << (status.has_frame && status.published_monotonic_ns <= now
                 ? static_cast<double>(now - status.published_monotonic_ns) / 1'000'000.0 : 0.0)
         << ",\"source_width\":" << status.width
         << ",\"source_height\":" << status.height
         << ",\"source_channels\":" << status.channels
         << ",\"source_fps\":" << status.source_fps
         << ",\"image_space\":\"" << (status.rectified ? "stereo_rectified" : "source_fisheye") << '"'
         << ",\"imu_available\":" << (imu.available ? "true" : "false") << "}";
    return body.str();
}

std::string calibration_json(
    const std::shared_ptr<fay_capture::StereoRectifier>& rectifier) {
    if (rectifier == nullptr || !rectifier->loaded()) {
        return "{\"available\":false}";
    }
    const auto& calibration = rectifier->calibration();
    const cv::Vec3d right_origin = rectifier->right_origin_in_left();
    const cv::Vec3d imu_origin = rectifier->imu_origin_in_left();
    const cv::Matx33d right_axes = calibration.rotation_right_from_left.t();
    const cv::Matx33d imu_axes = calibration.rotation_left_from_imu;
    std::ostringstream out;
    out << std::setprecision(10) << "{\"available\":true"
        << ",\"ready\":" << (rectifier->ready() ? "true" : "false")
        << ",\"image_space\":\"source_fisheye\""
        << ",\"extrinsics_convention\":\"p_cam1=R_cam1_cam0*p_cam0+t_cam1_cam0; p_cam0=R_cam0_imu*p_imu+t_cam0_imu\""
        << ",\"calibration_width\":" << calibration.calibration_size.width
        << ",\"calibration_height\":" << calibration.calibration_size.height
        << ",\"right_origin_in_left\":[" << right_origin[0] << ','
        << right_origin[1] << ',' << right_origin[2] << ']'
        << ",\"imu_extrinsics_available\":"
        << (calibration.has_imu_extrinsics ? "true" : "false")
        << ",\"imu_origin_in_left\":[" << imu_origin[0] << ','
        << imu_origin[1] << ',' << imu_origin[2] << ']'
        << ",\"right_axes_in_left\":[";
    for (int row = 0; row < 3; ++row) {
        if (row != 0) out << ',';
        out << '[' << right_axes(row, 0) << ',' << right_axes(row, 1) << ','
            << right_axes(row, 2) << ']';
    }
    out << "],\"imu_axes_in_left\":[";
    for (int row = 0; row < 3; ++row) {
        if (row != 0) out << ',';
        out << '[' << imu_axes(row, 0) << ',' << imu_axes(row, 1) << ','
            << imu_axes(row, 2) << ']';
    }
    out << "]}";
    return out.str();
}

bool parse_trajectory_row(const std::string& line, std::array<double, 4>& point) {
    std::istringstream row(line);
    std::string field;
    for (std::size_t index = 0; index < point.size(); ++index) {
        if (!std::getline(row, field, ',') || field.empty()) return false;
        try {
            point[index] = std::stod(field);
        } catch (const std::exception&) {
            return false;
        }
    }
    return true;
}

std::string trajectory_json(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) return "{\"available\":false,\"points\":[]}";
    input.seekg(0, std::ios::end);
    const std::streamoff size = input.tellg();
    constexpr std::streamoff kTailBytes = 256 * 1024;
    const std::streamoff start = std::max<std::streamoff>(0, size - kTailBytes);
    input.seekg(start, std::ios::beg);
    std::string line;
    if (start != 0) std::getline(input, line);  // discard a partial first line
    std::deque<std::array<double, 4>> points;
    constexpr std::size_t kMaxPoints = 750;
    while (std::getline(input, line)) {
        if (line.rfind("# spatial-generation ", 0) == 0) {
            points.clear();
            continue;
        }
        std::array<double, 4> point{};
        if (!parse_trajectory_row(line, point)) continue;
        points.push_back(point);
        if (points.size() > kMaxPoints) points.pop_front();
    }
    std::ostringstream output;
    output.precision(10);
    output << "{\"available\":true,\"points\":[";
    bool first = true;
    for (const auto& point : points) {
        if (!first) output << ',';
        first = false;
        output << '[' << point[1] << ',' << point[2] << ',' << point[3] << ']';
    }
    output << "]}";
    return output.str();
}

std::string latest_pose_json(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) return "{\"available\":false}";
    input.seekg(0, std::ios::end);
    const std::streamoff size = input.tellg();
    constexpr std::streamoff kTailBytes = 64 * 1024;
    const std::streamoff start = std::max<std::streamoff>(0, size - kTailBytes);
    input.seekg(start, std::ios::beg);
    std::string line;
    if (start != 0) std::getline(input, line);
    std::array<double, 4> latest{};
    bool available = false;
    while (std::getline(input, line)) {
        if (line.rfind("# spatial-generation ", 0) == 0) {
            available = false;
            continue;
        }
        std::array<double, 4> point{};
        if (parse_trajectory_row(line, point)) {
            latest = point;
            available = true;
        }
    }
    if (!available) return "{\"available\":false}";
    std::ostringstream output;
    output.precision(10);
    output << "{\"available\":true,\"timestamp\":" << latest[0]
           << ",\"point\":[" << latest[1] << ',' << latest[2] << ',' << latest[3]
           << "]}";
    return output.str();
}

std::string vio_status_json(const std::filesystem::path& path) {
    return read_live_json(path, 4096);
}

void send_json(int socket_fd, const std::string& payload) {
    std::ostringstream response;
    response << "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nCache-Control: no-cache\r\n"
             << "Content-Length: " << payload.size() << "\r\nConnection: close\r\n\r\n" << payload;
    (void)send_text(socket_fd, response.str());
}

bool send_event(int socket_fd, const char* event, const std::string& payload) {
    std::ostringstream message;
    message << "event: " << event << "\ndata: " << payload << "\n\n";
    return send_text(socket_fd, message.str());
}

void serve_client(int socket_fd, std::shared_ptr<JpegCache> cache,
                  std::shared_ptr<ImuMonitor> imu_monitor,
                  std::shared_ptr<fay_capture::StereoRectifier> rectifier,
                  Options options,
                  std::atomic<int>& active_clients) {
    const auto close_client = [&] {
        (void)::close(socket_fd);
        active_clients.fetch_sub(1, std::memory_order_relaxed);
    };
    timeval timeout{2, 0};
    (void)::setsockopt(socket_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
    char request[2048]{};
    const ssize_t received = ::recv(socket_fd, request, sizeof(request) - 1, 0);
    if (received <= 0) {
        close_client();
        return;
    }
    const std::string first_line(request, static_cast<std::size_t>(received));
    if (first_line.rfind("GET /stream.mjpg ", 0) == 0) {
        if (!send_text(socket_fd,
                       "HTTP/1.1 200 OK\r\n"
                       "Cache-Control: no-cache\r\n"
                       "Connection: close\r\n"
                       "Content-Type: multipart/x-mixed-replace; boundary=fayframe\r\n\r\n")) {
            close_client();
            return;
        }
        std::uint64_t generation = 0;
        std::vector<std::uint8_t> jpeg;
        while (!g_stop.load(std::memory_order_relaxed)) {
            // Keep the multipart response alive while the capture process is stopped or
            // between runs. Closing it after a quiet interval leaves browser pages frozen.
            if (!cache->wait_for_next(generation, jpeg)) {
                continue;
            }
            std::ostringstream header;
            header << "--fayframe\r\nContent-Type: image/jpeg\r\nContent-Length: "
                   << jpeg.size() << "\r\n\r\n";
            if (!send_text(socket_fd, header.str()) ||
                !send_all(socket_fd, jpeg.data(), jpeg.size()) ||
                !send_text(socket_fd, "\r\n")) {
                break;
            }
        }
        close_client();
        return;
    }
    if (first_line.rfind("GET /events ", 0) == 0) {
        if (!send_text(socket_fd,
                       "HTTP/1.1 200 OK\r\n"
                       "Content-Type: text/event-stream\r\n"
                       "Cache-Control: no-cache\r\n"
                       "Connection: keep-alive\r\n\r\n")) {
            close_client();
            return;
        }
        using Clock = std::chrono::steady_clock;
        auto next_imu = Clock::now();
        auto next_frame = next_imu;
        auto next_hand = next_imu;
        auto next_pose = next_imu;
        constexpr auto kImuInterval = std::chrono::milliseconds(33);
        constexpr auto kFrameInterval = std::chrono::milliseconds(100);
        constexpr auto kHandInterval = std::chrono::milliseconds(50);
        constexpr auto kPoseInterval = std::chrono::milliseconds(50);
        while (!g_stop.load(std::memory_order_relaxed)) {
            const auto now = Clock::now();
            if (now >= next_imu) {
                if (!send_event(socket_fd, "imu", imu_json(imu_monitor->snapshot()))) break;
                next_imu = now + kImuInterval;
            }
            if (now >= next_frame) {
                if (!send_event(socket_fd, "frame",
                                health_json(cache->status(), imu_monitor->snapshot()))) break;
                next_frame = now + kFrameInterval;
            }
            if (now >= next_hand) {
                const std::string payload = options.hand_status_path.empty()
                    ? read_last_json_line(options.hands_path)
                    : read_live_json(options.hand_status_path, 128 * 1024);
                if (!send_event(socket_fd, "hand", payload)) break;
                next_hand = now + kHandInterval;
            }
            if (now >= next_pose) {
                const std::string payload = std::string{"{\"pose\":"} +
                    latest_pose_json(options.trajectory_path) + ",\"vio\":" +
                    vio_status_json(options.vio_status_path) + '}';
                if (!send_event(socket_fd, "pose", payload)) break;
                next_pose = now + kPoseInterval;
            }
            std::this_thread::sleep_until(
                std::min({next_imu, next_frame, next_hand, next_pose}));
        }
        close_client();
        return;
    }
    if (first_line.rfind("GET /health ", 0) == 0) {
        const CacheStatus status = cache->status();
        const std::string payload = health_json(status, imu_monitor->snapshot());
        send_json(socket_fd, payload);
        close_client();
        return;
    }
    if (first_line.rfind("GET /api/status ", 0) == 0) {
        send_json(socket_fd, control_request(options.control_socket, "status"));
        close_client();
        return;
    }
    if (first_line.rfind("GET /api/spatial/status ", 0) == 0) {
        send_json(socket_fd, control_request(options.algorithm_control_socket, "status"));
        close_client();
        return;
    }
    if (first_line.rfind("GET /api/imu ", 0) == 0) {
        send_json(socket_fd, imu_json(imu_monitor->snapshot()));
        close_client();
        return;
    }
    if (first_line.rfind("GET /api/calibration ", 0) == 0) {
        send_json(socket_fd, calibration_json(rectifier));
        close_client();
        return;
    }
    if (first_line.rfind("GET /api/hands ", 0) == 0) {
        const std::string payload = options.hand_status_path.empty()
            ? read_last_json_line(options.hands_path)
            : read_live_json(options.hand_status_path, 128 * 1024);
        send_json(socket_fd, payload);
        close_client();
        return;
    }
    if (first_line.rfind("POST /api/recording/start ", 0) == 0) {
        send_json(socket_fd, control_request(options.control_socket, "start_recording"));
        close_client();
        return;
    }
    if (first_line.rfind("POST /api/recording/stop ", 0) == 0) {
        const std::string response = control_request(options.control_socket, "stop_recording");
        const std::string session = json_string_field(response, "session");
        if (!session.empty() && !options.algorithm_control_socket.empty()) {
            (void)control_request(options.algorithm_control_socket, "snapshot " + session, 5000);
        }
        send_json(socket_fd, response);
        close_client();
        return;
    }
    if (first_line.rfind("POST /api/capture/stop ", 0) == 0) {
        const std::string status = control_request(options.control_socket, "status");
        const std::string session = json_string_field(status, "session");
        if (!session.empty() && status.find("\"recording\":true") != std::string::npos) {
            (void)control_request(options.control_socket, "stop_recording", 5000);
            if (!options.algorithm_control_socket.empty()) {
                (void)control_request(options.algorithm_control_socket, "snapshot " + session, 5000);
            }
        }
        send_json(socket_fd, control_request(options.control_socket, "shutdown"));
        close_client();
        return;
    }
    if (first_line.rfind("POST /api/spatial/start ", 0) == 0) {
        send_json(socket_fd, control_request(options.algorithm_control_socket, "start", 5000));
        close_client();
        return;
    }
    if (first_line.rfind("POST /api/spatial/stop ", 0) == 0) {
        send_json(socket_fd, control_request(options.algorithm_control_socket, "stop", 5000));
        close_client();
        return;
    }
    if (first_line.rfind("POST /api/spatial/restart ", 0) == 0) {
        send_json(socket_fd, control_request(options.algorithm_control_socket, "restart", 5000));
        close_client();
        return;
    }
    if (first_line.rfind("GET /vio/trajectory ", 0) == 0) {
        send_json(socket_fd, trajectory_json(options.trajectory_path));
        close_client();
        return;
    }
    if (first_line.rfind("GET /vio/pose ", 0) == 0) {
        send_json(socket_fd, latest_pose_json(options.trajectory_path));
        close_client();
        return;
    }
    if (first_line.rfind("GET /vio/status ", 0) == 0) {
        send_json(socket_fd, vio_status_json(options.vio_status_path));
        close_client();
        return;
    }
    if (first_line.rfind("GET / ", 0) == 0) {
 #if 0
        static constexpr char kLegacyPage[] =
            "<!doctype html><html><head><meta charset=\"utf-8\"><title>FayCapture Live</title>"
            "<style>body{margin:0;background:#111;color:#ddd;font:14px sans-serif}"
            "main{max-width:1600px;margin:20px auto;padding:0 16px}img{width:100%;display:block}.grid{display:grid;grid-template-columns:2fr 1fr;gap:16px}"
            "canvas{width:100%;aspect-ratio:1;background:#181818;border:1px solid #444}#vio{margin:6px 0;font:13px ui-monospace,monospace;line-height:1.5}#status{margin:0 0 10px;color:#7ee787}#status.stale{color:#f2cc60}"
            "@media(max-width:900px){.grid{grid-template-columns:1fr}}</style></head>"
            "<body><main><div id=\"status\">Connecting preview…</div><div class=\"grid\"><img src=\"/stream.mjpg\" alt=\"Live stereo\">"
            "<section><div>VIO trajectory (top view X–Z, metres)</div><div id=\"vio\">Waiting for VIO pose…</div><canvas id=\"traj\" width=\"600\" height=\"600\"></canvas></section></div>"
            "<script>const s=document.getElementById('status');async function h(){try{const x=await fetch('/health',{cache:'no-store'});const j=await x.json();"
            "s.textContent=j.live?'Live · frame '+j.stream_sequence:'No current capture · last frame age '+j.age_ms+' ms';s.className=j.live?'':'stale'}catch(e){s.textContent='Preview status unavailable';s.className='stale'}}h();setInterval(h,1000)</script>"
            "<script>const c=document.getElementById('traj'),g=c.getContext('2d'),v=document.getElementById('vio'),f=n=>n.toFixed(3);async function t(){try{const R=await Promise.all([fetch('/vio/trajectory',{cache:'no-store'}),fetch('/vio/status',{cache:'no-store'})]),j=await R[0].json(),u=await R[1].json(),p=j.points||[];g.fillStyle='#181818';g.fillRect(0,0,c.width,c.height);if(!p.length){v.textContent='Waiting for VIO pose…';return}const q=p[p.length-1],D=Math.hypot(q[0],q[1],q[2]),T=u.available?' · '+u.algorithm+' processing: '+f(u.latest_ms)+' ms (avg '+f(u.average_ms)+' ms)':'';v.innerHTML='Current position (m): X '+f(q[0])+' · Y '+f(q[1])+' · Z '+f(q[2])+'<br>Distance from initial point: <b>'+f(D)+' m</b>'+T;let a=0,b=0,d=0,e=0;for(const w of p){a=Math.min(a,w[0]);b=Math.max(b,w[0]);d=Math.min(d,w[2]);e=Math.max(e,w[2])}const r=Math.max(b-a,e-d,.05)*1.25,x=(a+b)/2,z=(d+e)/2,P=w=>[c.width/2+(w[0]-x)*c.width/r,c.height/2-(w[2]-z)*c.height/r],O=P([0,0,0]);g.strokeStyle='#444';g.lineWidth=1;g.beginPath();g.moveTo(0,O[1]);g.lineTo(c.width,O[1]);g.moveTo(O[0],0);g.lineTo(O[0],c.height);g.stroke();g.strokeStyle='#58a6ff';g.lineWidth=2;g.beginPath();p.forEach((w,i)=>{const A=P(w);i?g.lineTo(A[0],A[1]):g.moveTo(A[0],A[1])});g.stroke();g.fillStyle='#3fb950';g.beginPath();g.arc(O[0],O[1],6,0,7);g.fill();g.fillStyle='#ddd';g.font='12px sans-serif';g.fillText('initial (0,0,0)',O[0]+8,O[1]-8);const A=P(q);g.fillStyle='#f85149';g.beginPath();g.arc(A[0],A[1],5,0,7);g.fill();g.fillStyle='#aaa';g.fillText('scale '+f(r)+' m',8,18)}catch(e){v.textContent='VIO status unavailable'}}t();setInterval(t,500)</script>"
            "</main></body></html>";
 #endif
        static constexpr char kPage[] = R"FAY(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FaySense VI Capture</title>
<style>
:root{--bg:#0b0e11;--panel:#13181d;--panel2:#182027;--line:#2b353e;--text:#e7edf2;--muted:#84919b;--cyan:#48c7d8;--green:#62d58b;--amber:#f2b84b;--red:#ed6a69;--blue:#6ea8fe}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:13px Inter,ui-sans-serif,system-ui,-apple-system,sans-serif}.app{max-width:1800px;margin:0 auto;padding:18px 22px 24px}
.topbar{display:flex;align-items:center;justify-content:space-between;gap:18px;margin-bottom:16px;min-width:0}.brand{display:flex;align-items:center;gap:13px;min-width:0}.brand>div:last-child{min-width:0}.mark{width:34px;height:34px;border:1px solid var(--cyan);position:relative;background:linear-gradient(135deg,#17262d,#0e1418);flex:0 0 auto}.mark:before,.mark:after{content:"";position:absolute;background:var(--cyan)}.mark:before{width:17px;height:1px;left:8px;top:16px}.mark:after{height:17px;width:1px;left:16px;top:8px}.brand h1{font-size:17px;line-height:1.1;margin:0;font-weight:650;overflow-wrap:anywhere}.brand p{color:var(--muted);font-size:11px;margin:4px 0 0;letter-spacing:.08em;text-transform:uppercase;overflow-wrap:anywhere}
.controls{display:flex;align-items:center;gap:8px;flex-wrap:wrap;justify-content:flex-end}.btn{border:1px solid var(--line);background:#182027;color:var(--text);padding:9px 13px;border-radius:5px;cursor:pointer;font:inherit}.btn:hover{border-color:#62717c;background:#202b33}.btn:disabled{opacity:.45;cursor:default}.btn.record{border-color:var(--green);color:#b8f0ca}.btn.record.active{border-color:var(--amber);color:#ffd98b;background:#312719}.btn.spatial{border-color:#386f78;color:#9de6ee}.btn.spatial.active{border-color:var(--cyan);background:#142a30;color:#b7f4fa}.btn.spatial.degraded{border-color:var(--amber);background:#312719;color:#ffd98b}.btn.stop{border-color:#944b4b;color:#ffb4b4}.chip{display:inline-flex;align-items:center;gap:6px;border:1px solid var(--line);border-radius:999px;padding:6px 9px;color:var(--muted);font-size:11px}.chip i{width:7px;height:7px;border-radius:50%;background:#69747b}.chip.live{color:var(--green);border-color:#2f6946}.chip.live i{background:var(--green)}.chip.rec{color:var(--amber);border-color:#795a28}.chip.rec i{background:var(--amber)}
.layout{display:grid;grid-template-columns:minmax(0,1.55fr) minmax(430px,.95fr);gap:12px;align-items:stretch;min-width:0}.panel{background:var(--panel);border:1px solid var(--line);border-radius:7px;overflow:hidden;min-width:0}.panel-head,.subhead{display:flex;align-items:center;justify-content:space-between;min-width:0;background:rgba(255,255,255,.015)}.panel-head{padding:11px 14px;border-bottom:1px solid var(--line)}.subhead{padding:9px 12px;border-bottom:1px solid var(--line)}.panel-head h2,.subhead h3{font-size:12px;text-transform:uppercase;letter-spacing:.12em;color:#c2ced6;margin:0;font-weight:650}.panel-head span,.subhead span{font-size:11px;color:var(--muted);white-space:nowrap}.stream-panel{height:100%;display:flex;flex-direction:column}
.frame-wrap{background:#050708;padding:10px 12px;min-width:0}.image-stage{position:relative;min-width:0}.image-stage img{display:block;width:100%;max-width:100%;height:auto;max-height:390px;object-fit:contain;background:#050708}.image-stage canvas{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}.meta{display:grid;grid-template-columns:repeat(4,1fr);gap:1px;background:var(--line);min-width:0}.meta div{background:var(--panel2);padding:9px 12px;min-width:0}.meta b{display:block;color:var(--muted);font-size:10px;font-weight:500;text-transform:uppercase;letter-spacing:.08em;margin-bottom:3px}.meta strong{font-size:14px;font-weight:600;overflow-wrap:anywhere}
.imu-dock{display:grid;grid-template-columns:1fr 1fr;gap:1px;background:var(--line);border-top:1px solid var(--line);min-width:0}.imu-panel{background:var(--panel2);min-width:0}.telemetry{padding:8px 12px 9px}.axis{display:grid;grid-template-columns:31px minmax(0,1fr) 76px;gap:7px;align-items:center;margin:7px 0}.axis code{font:11px ui-monospace,monospace;color:#c8d5dd}.track{height:8px;background:#0c1114;border:1px solid #28323a;position:relative}.track:before{content:"";position:absolute;left:50%;top:0;bottom:0;width:1px;background:#4d5b65}.fill{position:absolute;top:1px;bottom:1px;background:var(--cyan);min-width:2px}.fill.neg{background:var(--amber)}.axis output{text-align:right;color:#d9e2e8;font:11px ui-monospace,monospace;white-space:nowrap}.orientation{padding:8px 12px 9px}.orientation canvas{width:100%;max-width:100%;height:190px;background:#0d1216;display:block}
.side{height:100%;display:grid;grid-template-rows:auto auto 1fr;gap:12px}.metric-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:1px;background:var(--line)}.metric{background:var(--panel2);padding:11px 12px;min-width:0}.metric label{display:block;color:var(--muted);font-size:9px;text-transform:uppercase;letter-spacing:.08em;margin-bottom:6px}.metric strong{font-size:18px;font-weight:600}.metric small{display:block;color:var(--muted);font-size:10px;margin-top:4px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}.vio-box{padding:10px 12px}.vio-box canvas{width:100%;height:150px;display:block;background:#0d1216}.vio-values{display:flex;align-items:center;gap:18px;margin-top:8px;padding:7px 9px;background:#10161b;border-left:2px solid var(--cyan);font:11px ui-monospace,monospace;color:var(--muted)}.vio-values strong{color:#d9e2e8;font-weight:600}.spatial-panel{display:flex;flex-direction:column}.scene{padding:10px 12px;display:flex;flex:1;flex-direction:column}.scene canvas{width:100%;height:235px;min-height:210px;background:#0d1216;display:block}.legend{display:flex;gap:14px;color:var(--muted);font-size:10px;margin-top:7px;flex-wrap:wrap}.legend span:before{content:"";display:inline-block;width:9px;height:2px;margin-right:5px;vertical-align:middle;background:#b8c6ce}.legend .imu:before{background:var(--green)}.legend .left:before{background:var(--cyan)}.legend .right:before{background:var(--red)}.scene-note{color:var(--muted);font-size:10px;margin-top:6px;overflow-wrap:anywhere}.raw-status{margin-top:auto;display:flex;align-items:center;justify-content:space-between;gap:14px;flex-wrap:wrap;border-top:1px solid var(--line);padding:10px 12px;background:#10161b;color:var(--muted);font-size:10px}.raw-status strong{color:#cbd6dc;font-weight:500}
@media(max-width:1200px){.layout{grid-template-columns:1fr}.side{height:auto;grid-template-columns:1fr 1fr;grid-template-rows:auto auto}.side .status-panel{grid-column:1/-1}.spatial-panel{min-height:360px}}@media(max-width:720px){.app{padding:13px 10px}.topbar{align-items:flex-start;flex-direction:column}.brand{width:100%}.controls{width:100%;display:grid;grid-template-columns:1fr 1fr;justify-content:stretch}.controls .chip,.controls .btn{width:100%;justify-content:center}.meta{grid-template-columns:repeat(2,1fr)}.imu-dock,.side{grid-template-columns:1fr}.side .status-panel{grid-column:auto}.metric strong{font-size:16px}.vio-values{gap:10px;justify-content:space-between}.image-stage img{max-height:none}.raw-status{align-items:flex-start;flex-direction:column;gap:4px}}
body.ui-portrait .app{max-width:980px;padding:13px 12px 20px}body.ui-portrait .topbar{align-items:flex-start;flex-direction:column}.ui-portrait .brand{width:100%}.ui-portrait .controls{width:100%;display:grid;grid-template-columns:1fr 1fr;justify-content:stretch}.ui-portrait .controls .chip,.ui-portrait .controls .btn{width:100%;justify-content:center}.ui-portrait .layout{grid-template-columns:1fr}.ui-portrait .side{height:auto;grid-template-columns:1fr;grid-template-rows:auto auto auto}.ui-portrait .side .status-panel{grid-column:auto}.ui-portrait .meta{grid-template-columns:repeat(2,1fr)}.ui-portrait .imu-dock{grid-template-columns:1fr}.ui-portrait .image-stage img{max-height:none}
</style>
</head>
<body>
<main class="app">
<header class="topbar"><div class="brand"><div class="mark"></div><div><h1>FaySense VI Capture</h1><p>stereo inertial acquisition / live operations</p></div></div><div class="controls"><span id="captureChip" class="chip"><i></i>CAPTURE</span><span id="recordChip" class="chip"><i></i>STANDBY</span><button id="spatialBtn" class="btn spatial" disabled>Spatial pending</button><button id="recordBtn" class="btn record">Start recording</button><button id="captureBtn" class="btn stop">Stop capture</button></div></header>
<section class="layout">
<section class="panel stream-panel"><div class="panel-head"><h2>Stereo stream</h2><span id="streamState">Waiting for sensor</span></div><div class="frame-wrap"><div class="image-stage"><img id="stereoImage" src="/stream.mjpg" alt="Live stereo stream"><canvas id="handOverlay"></canvas></div></div><div class="meta"><div><b>Camera</b><strong>FS-VI80-S80C</strong></div><div><b>Per eye</b><strong id="cameraResolution">--</strong></div><div><b>Source rate</b><strong id="cameraFps">--</strong></div><div><b>Sensor timestamp</b><strong id="frameTimestamp">--</strong></div></div><div class="imu-dock"><section class="imu-panel"><div class="subhead"><h3>IMU telemetry</h3><span id="imuDisplayRate">30 Hz display</span></div><div class="telemetry"><div id="gyroBars"></div><div id="accelBars"></div></div></section><section class="imu-panel"><div class="subhead"><h3>IMU attitude</h3><span>complementary estimate</span></div><div class="orientation"><canvas id="attitudeCanvas" width="620" height="330"></canvas></div></section></div><div class="raw-status"><span>frame <strong id="footerFrame">--</strong> · IMU source <strong id="footerImuRate">--</strong> · Hand 3D <strong id="footerHand">--</strong></span><span id="footerState">control channel pending</span></div></section>
<aside class="side"><section class="panel status-panel"><div class="panel-head"><h2>System status</h2><span id="statusText">Connecting</span></div><div class="metric-grid"><div class="metric"><label>Recorded frames</label><strong id="frames">--</strong><small id="frameDrops">drop --</small></div><div class="metric"><label>VIO latency</label><strong id="vioLatency">--</strong><small id="vioAverage">avg --</small></div><div class="metric"><label>Hand 3D</label><strong id="handCount">--</strong><small id="handPerf">waiting</small></div></div></section><section class="panel"><div class="panel-head"><h2>VIO position</h2><span>45° corner / metres</span></div><div class="vio-box"><canvas id="vioCanvas" width="760" height="320"></canvas><div class="vio-values"><span>X: <strong id="vioX">--</strong></span><span>Y: <strong id="vioY">--</strong></span><span>Z: <strong id="vioZ">--</strong></span></div></div></section><section class="panel spatial-panel"><div class="panel-head"><h2>Spatial view</h2><span id="sceneState">overhead worktable</span></div><div class="scene"><canvas id="sceneCanvas" width="760" height="470"></canvas><div class="legend"><span>Stereo frames</span><span class="imu">IMU frame</span><span class="left">Left hand</span><span class="right">Right hand</span></div><div id="sceneNote" class="scene-note">SDK factory extrinsics · camera0 coordinate frame · source fisheye hand rays.</div></div></section></aside>
</section>
</main>
<script>
const $=id=>document.getElementById(id),fmt=(n,d=3)=>Number.isFinite(Number(n))?Number(n).toFixed(d):"--";
const state={health:{},capture:{},calibration:{available:false,right_origin_in_left:[.080514,.000941,.000451],imu_origin_in_left:[-.0045,.014439,-.014182],right_axes_in_left:[[.999816,-.004502,-.018673],[.004493,.99999,-.000526],[.018675,.000442,.999826]],imu_axes_in_left:[[-.999778,.012239,-.017139],[-.013007,-.998881,.045468],[-.016563,.04568,.998819]]},spatial:{available:false,enabled:true,configured:true,healthy:false,generation:0,vio:{configured:true,running:false},hand:{configured:true,running:false}},imu:{gyro:[0,0,0],accel:[0,0,0],rpy:[0,0,0]},displayImu:{gyro:[0,0,0],accel:[0,0,0],rpy:[0,0,0]},hands:{hands:[],image_hands:{left:[],right:[]}},handHistory:[],displayFrameSequence:0,spatialHands:[],spatialHandFrame:0,traj:{points:[]},pose:{available:false},vio:{available:false}};
const BONES=[[0,1],[1,2],[2,3],[3,4],[0,5],[5,6],[6,7],[7,8],[5,9],[9,10],[10,11],[11,12],[9,13],[13,14],[14,15],[15,16],[13,17],[17,18],[18,19],[19,20],[0,17]],HAND_COLORS=["#48c7d8","#ed6a69"];
const handFilters=new Map(),TABLE_Y=.55,FRAME_AXES=["#ed6a69","#62d58b","#6ea8fe"];
async function getJson(url,opts){const r=await fetch(url,Object.assign({cache:"no-store"},opts||{}));if(!r.ok)throw new Error(r.status);return await r.json()}
function setText(id,value){$(id).textContent=value}
function setChip(el,active,label,recording=false){el.className="chip "+(active?(recording?"rec":"live"):"");el.innerHTML="<i></i>"+label}
function vioActive(){const s=state.spatial||{},v=s.vio||{};return !!(s.available&&s.enabled&&v.configured&&v.running)}
function handActive(){const s=state.spatial||{},h=s.hand||{};return !!(s.available&&s.enabled&&h.configured&&h.running)}
function resetSpatialData(){state.hands={hands:[],image_hands:{left:[],right:[]}};state.handHistory=[];state.spatialHands=[];state.spatialHandFrame=0;state.traj={points:[]};state.pose={available:false};state.vio={available:false};handFilters.clear()}
function applySpatial(spatial){const previous=state.spatial||{},available=!!(spatial&&spatial.available!==false&&spatial.ok!==false);state.spatial=available?spatial:{available:false,enabled:false,configured:false,healthy:false,generation:previous.generation||0,vio:{configured:false,running:false},hand:{configured:false,running:false}};const s=state.spatial,button=$("spatialBtn"),changed=Number(previous.generation||0)!==Number(s.generation||0)||!!previous.enabled!==!!s.enabled;button.disabled=!s.available||!s.configured;if(!s.available){button.textContent="Spatial unavailable";button.className="btn spatial"}else if(!s.configured){button.textContent="Spatial disabled in config";button.className="btn spatial"}else if(s.enabled&&s.healthy===false){button.textContent="Restart spatial";button.className="btn spatial degraded"}else if(s.enabled){button.textContent="Disable spatial";button.className="btn spatial active"}else{button.textContent="Enable spatial";button.className="btn spatial"}if(changed||!s.enabled)resetSpatialData();if(!vioActive()){setText("vioLatency",s.enabled&&s.vio&&s.vio.configured?"INIT":"OFF");setText("vioAverage",s.vio&&s.vio.configured?(s.enabled?"initializing":"spatial disabled"):"disabled in config");setText("vioX","--");setText("vioY","--");setText("vioZ","--")}if(!handActive()){setText("handCount",s.enabled&&s.hand&&s.hand.configured?"INIT":"OFF");setText("handPerf",s.hand&&s.hand.configured?(s.enabled?"initializing":"spatial disabled"):"disabled in config");setText("footerHand","--")}}
function applyCalibration(calibration){if(!calibration||calibration.available===false)return;state.calibration=calibration;const i=calibration.imu_origin_in_left||[0,0,0],r=calibration.right_origin_in_left||[0,0,0];setText("sceneNote",`SDK factory extrinsics · CAM R ${fmt(r[0]*1000,1)}, ${fmt(r[1]*1000,1)}, ${fmt(r[2]*1000,1)} mm · IMU ${fmt(i[0]*1000,1)}, ${fmt(i[1]*1000,1)}, ${fmt(i[2]*1000,1)} mm in CAM L`)}
function createBars(target,labels,unit){const controls=[];for(const name of labels){const row=document.createElement("div");row.className="axis";row.innerHTML="<code>"+name+"</code><div class=\"track\"><span class=\"fill\"></span></div><output>0.00 "+unit+"</output>";$(target).appendChild(row);controls.push({fill:row.querySelector(".fill"),output:row.querySelector("output"),unit})}return controls}
const gyroUi=createBars("gyroBars",["GX","GY","GZ"],"rad/s"),accelUi=createBars("accelBars",["AX","AY","AZ"],"m/s²");
function updateBars(controls,values,scale){controls.forEach((item,index)=>{const value=Number(values[index]||0),ratio=Math.min(1,Math.abs(value)/scale),left=value>=0?50:50-ratio*50;item.fill.className="fill "+(value<0?"neg":"");item.fill.style.left=left+"%";item.fill.style.width=(ratio*50)+"%";item.output.textContent=fmt(value,2)+" "+item.unit})}
function rotate(point,rpy){let [x,y,z]=point,[r,p,w]=rpy||[0,0,0],cr=Math.cos(r),sr=Math.sin(r),cp=Math.cos(p),sp=Math.sin(p),cy=Math.cos(w),sy=Math.sin(w);let a=cy*x-sy*y,b=sy*x+cy*y,c=z,d=cp*a+sp*c,e=b,f=-sp*a+cp*c;return[cr*d-sr*e,sr*d+cr*e,f]}
function drawAttitude(rpy){const c=$("attitudeCanvas"),g=c.getContext("2d"),w=c.width,h=c.height;g.fillStyle="#0d1216";g.fillRect(0,0,w,h);const origin=[w/2,h*.56],scale=Math.min(w,h)*.28,axes=[[[1,0,0],"#48c7d8","X"],[[0,1,0],"#62d58b","Y"],[[0,0,1],"#ed6a69","Z"]];g.strokeStyle="#253039";g.lineWidth=1;for(let i=-3;i<=3;i++){g.beginPath();g.moveTo(0,h/2+i*32);g.lineTo(w,h/2+i*32);g.stroke()}axes.forEach(([axis,color,label])=>{const q=rotate(axis,rpy),x=origin[0]+q[0]*scale,y=origin[1]-q[2]*scale;g.strokeStyle=color;g.lineWidth=3;g.beginPath();g.moveTo(origin[0],origin[1]);g.lineTo(x,y);g.stroke();g.fillStyle=color;g.font="12px ui-monospace";g.fillText(label,x+6,y+4)})}
function iso(point){const yaw=Math.PI/4,pitch=Math.PI/6,x=Math.cos(yaw)*point[0]-Math.sin(yaw)*point[2],depth=Math.sin(yaw)*point[0]+Math.cos(yaw)*point[2],y=Math.cos(pitch)*point[1]-Math.sin(pitch)*depth;return[x,y]}
function drawVio(){const c=$("vioCanvas"),g=c.getContext("2d"),w=c.width,h=c.height;g.fillStyle="#0d1216";g.fillRect(0,0,w,h);if(!vioActive()){const s=state.spatial||{},v=s.vio||{},message=!s.available?"Waiting for algorithm supervisor":!s.enabled?"Spatial computing disabled":!v.configured?"VIO disabled by configuration":"Initializing Basalt VIO";g.fillStyle="#84919b";g.font="13px system-ui";g.fillText(message,18,26);return}let points=(state.traj.points||[]).slice(-600);if(state.pose.available&&state.pose.point){const p=state.pose.point;if(!points.length||points[points.length-1].some((v,i)=>Math.abs(v-p[i])>1e-7))points.push(p)}if(!points.length){g.fillStyle="#84919b";g.font="13px system-ui";g.fillText("Waiting for Basalt pose",18,26);return}const projected=points.map(iso),originProjected=iso([0,0,0]),xs=projected.map(p=>p[0]).concat(originProjected[0]),ys=projected.map(p=>p[1]).concat(originProjected[1]),minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys),range=Math.max(maxX-minX,maxY-minY,.08)*1.35,cx=(minX+maxX)/2,cy=(minY+maxY)/2,P=q=>[w/2+(q[0]-cx)*w/range,h/2-(q[1]-cy)*h/range],origin=P(originProjected);const axisLength=range*.18,axes=[[[axisLength,0,0],"#48c7d8","X"],[[0,axisLength,0],"#62d58b","Y"],[[0,0,axisLength],"#ed6a69","Z"]];axes.forEach(([axis,color,label])=>{const q=P(iso(axis));g.strokeStyle=color;g.lineWidth=2;g.beginPath();g.moveTo(...origin);g.lineTo(...q);g.stroke();g.fillStyle=color;g.font="10px ui-monospace";g.fillText(label,q[0]+4,q[1])});g.strokeStyle="#48c7d8";g.lineWidth=2.5;g.beginPath();projected.forEach((p,i)=>{const q=P(p);i?g.lineTo(...q):g.moveTo(...q)});g.stroke();g.fillStyle="#62d58b";g.beginPath();g.arc(...origin,5,0,Math.PI*2);g.fill();const end=P(projected[projected.length-1]);g.fillStyle="#ed6a69";g.beginPath();g.arc(...end,5,0,Math.PI*2);g.fill();const last=state.pose.available&&state.pose.point?state.pose.point:points[points.length-1];setText("vioX",fmt(last[0],4));setText("vioY",fmt(last[1],4));setText("vioZ",fmt(last[2],4))}
function drawSkeleton(g,landmarks,color,project){g.strokeStyle=color;g.lineWidth=3;for(const [a,b] of BONES){if(!landmarks[a]||!landmarks[b])continue;const p=project(landmarks[a]),q=project(landmarks[b]);g.beginPath();g.moveTo(...p);g.lineTo(...q);g.stroke()}g.fillStyle=color;for(const point of landmarks){if(!point)continue;const p=project(point);g.beginPath();g.arc(...p,4,0,Math.PI*2);g.fill()}}
function vsub(a,b){return a.map((v,i)=>v-b[i])}function vadd(a,b){return a.map((v,i)=>v+b[i])}function vscale(a,s){return a.map(v=>v*s)}function vdot(a,b){return a.reduce((s,v,i)=>s+v*b[i],0)}function vcross(a,b){return[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}function vnorm(a){const n=Math.hypot(...a)||1;return a.map(v=>v/n)}
const SCENE_EYE=[0,-2.35,-.18],SCENE_TARGET=[0,.55,1.05],SCENE_FORWARD=vnorm(vsub(SCENE_TARGET,SCENE_EYE)),SCENE_RIGHT=vnorm(vcross(SCENE_FORWARD,[0,-1,0])),SCENE_UP=vcross(SCENE_RIGHT,SCENE_FORWARD);
function sceneProject(point,w,h){const q=vsub(point,SCENE_EYE),depth=Math.max(.04,vdot(q,SCENE_FORWARD)),focal=Math.min(w,h)*1.02;return[w*.5+vdot(q,SCENE_RIGHT)*focal/depth,h*.54-vdot(q,SCENE_UP)*focal/depth]}
function matColumn(matrix,index){return[matrix[0][index],matrix[1][index],matrix[2][index]]}
function drawFrame(g,P,origin,matrix,label,offset){const physical=P(origin),o=[physical[0]+offset[0],physical[1]+offset[1]];g.save();g.setLineDash([3,3]);g.strokeStyle="rgba(184,198,206,.36)";g.lineWidth=1;g.beginPath();g.moveTo(...physical);g.lineTo(...o);g.stroke();g.restore();g.fillStyle="#dce6ec";g.beginPath();g.arc(...physical,2.8,0,Math.PI*2);g.fill();g.fillStyle="#10161b";g.strokeStyle="#73838d";g.lineWidth=1;g.beginPath();g.arc(...o,5,0,Math.PI*2);g.fill();g.stroke();for(let i=0;i<3;i++){const projected=P(vadd(origin,vscale(matColumn(matrix,i),.12))),direction=vnorm([projected[0]-physical[0],projected[1]-physical[1]]),q=[o[0]+direction[0]*24,o[1]+direction[1]*24];g.strokeStyle=FRAME_AXES[i];g.lineWidth=2.4;g.beginPath();g.moveTo(...o);g.lineTo(...q);g.stroke();g.fillStyle=FRAME_AXES[i];g.beginPath();g.arc(...q,2.8,0,Math.PI*2);g.fill()}g.fillStyle="#d8e2e8";g.font="10px ui-monospace";const tw=g.measureText(label).width;g.fillText(label,o[0]-tw*.5,o[1]-11)}
function oneEuro(key,value,time){let f=handFilters.get(key);if(!f||time-f.time>.25){f={value,derivative:0,time};handFilters.set(key,f);return value}const dt=Math.max(.001,time-f.time),aD=1/(1+1/(2*Math.PI*1.0*dt)),derivative=aD*((value-f.value)/dt)+(1-aD)*f.derivative,cutoff=1.7+.45*Math.abs(derivative),alpha=1/(1+1/(2*Math.PI*cutoff*dt)),filtered=alpha*value+(1-alpha)*f.value;f.value=filtered;f.derivative=derivative;f.time=time;return filtered}
function filterSpatialHands(hands,time){return hands.map((hand,hi)=>{const id=(hand.model_handedness||"hand")+":"+hi,landmarks=(hand.landmarks||[]).map((p,pi)=>p?p.map((v,axis)=>oneEuro(id+":"+pi+":"+axis,Number(v),time)):p);return Object.assign({},hand,{landmarks})})}
function frameDelta(hand){const current=Number(state.displayFrameSequence||state.health.stream_sequence||0),processed=Number(hand&&hand.frame_sequence||0);return current&&processed?current-processed:0}
function overlayHand(){if(!state.handHistory.length)return state.hands;const sequence=Number(state.displayFrameSequence||0);if(!sequence)return state.hands;return state.handHistory.reduce((best,item)=>Math.abs(Number(item.frame_sequence||0)-sequence)<Math.abs(Number(best.frame_sequence||0)-sequence)?item:best,state.handHistory[0])}
function drawScene(){const c=$("sceneCanvas"),g=c.getContext("2d"),w=c.width,h=c.height,P=p=>sceneProject(p,w,h);g.fillStyle="#0d1216";g.fillRect(0,0,w,h);const corners=[[-.72,TABLE_Y,.12],[.72,TABLE_Y,.12],[.72,TABLE_Y,1.48],[-.72,TABLE_Y,1.48]].map(P);g.fillStyle="#111b22";g.beginPath();corners.forEach((p,i)=>i?g.lineTo(...p):g.moveTo(...p));g.closePath();g.fill();g.strokeStyle="#36505f";g.lineWidth=1.5;g.stroke();g.strokeStyle="#233943";g.lineWidth=1;for(let x=-.6;x<=.61;x+=.15){const a=P([x,TABLE_Y,.12]),b=P([x,TABLE_Y,1.48]);g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke()}for(let z=.2;z<=1.41;z+=.15){const a=P([-.72,TABLE_Y,z]),b=P([.72,TABLE_Y,z]);g.beginPath();g.moveTo(...a);g.lineTo(...b);g.stroke()}const calibration=state.calibration||{},leftOrigin=[0,0,0],rightOrigin=calibration.right_origin_in_left||[.080514,.000941,.000451],imuOrigin=calibration.imu_origin_in_left||[-.0045,.014439,-.014182],identity=[[1,0,0],[0,1,0],[0,0,1]],rightAxes=calibration.right_axes_in_left||[[.999816,-.004502,-.018673],[.004493,.99999,-.000526],[.018675,.000442,.999826]],imuAxes=calibration.imu_axes_in_left||[[-.999778,.012239,-.017139],[-.013007,-.998881,.045468],[-.016563,.04568,.998819]];const l=P(leftOrigin),r=P(rightOrigin);g.strokeStyle="#9aaab4";g.lineWidth=5;g.beginPath();g.moveTo(...l);g.lineTo(...r);g.stroke();const tableNearLeft=P([-.5,TABLE_Y,.16]),tableNearRight=P([.5,TABLE_Y,.16]);g.strokeStyle="rgba(72,199,216,.18)";g.lineWidth=1;for(const origin of [leftOrigin,rightOrigin]){const o=P(origin);for(const q of [tableNearLeft,tableNearRight]){g.beginPath();g.moveTo(...o);g.lineTo(...q);g.stroke()}}drawFrame(g,P,leftOrigin,identity,"CAM L",[-78,-18]);drawFrame(g,P,rightOrigin,rightAxes,"CAM R",[78,-18]);drawFrame(g,P,imuOrigin,imuAxes,"IMU",[0,-64]);const gap=Number(state.displayFrameSequence||state.health.stream_sequence||0)-Number(state.spatialHandFrame||0),hands=handActive()&&Math.abs(gap)<=8?state.spatialHands:[];hands.forEach((hand,index)=>{const handedness=(hand.handedness||hand.model_handedness||"").toLowerCase(),color=handedness==="left"?HAND_COLORS[0]:handedness==="right"?HAND_COLORS[1]:HAND_COLORS[index%2],landmarks=hand.landmarks||[];g.save();g.globalAlpha=.16;drawSkeleton(g,landmarks.map(p=>p?[p[0],TABLE_Y,p[2]]:p),color,P);g.restore();drawSkeleton(g,landmarks,color,P);if(landmarks[0]){const wrist=P(landmarks[0]);g.fillStyle=color;g.font="11px ui-monospace";g.fillText((handedness||"hand").toUpperCase(),wrist[0]+7,wrist[1]-8)}});const s=state.spatial||{},hand=s.hand||{},label=hands.length?hands.length+" stereo hand"+(hands.length>1?"s":"")+(gap?" · "+Math.abs(gap)+"f hold":""):!s.available?"algorithm supervisor unavailable":!s.enabled?"spatial computing disabled":!hand.configured?"hand tracker disabled in config":hand.running?"worktable / sensor frames":"hand tracker initializing";setText("sceneState",label)}
function overlayProject(point,eye,width,height,canvasWidth,canvasHeight){return[(Number(point[0])+eye*width)*canvasWidth/(2*width),Number(point[1])*canvasHeight/height]}
function drawOverlay(){const image=$("stereoImage"),canvas=$("handOverlay"),rect=image.getBoundingClientRect();if(rect.width<2||rect.height<2)return;const dpr=Math.min(window.devicePixelRatio||1,2),pixelWidth=Math.round(rect.width*dpr),pixelHeight=Math.round(rect.height*dpr);if(canvas.width!==pixelWidth||canvas.height!==pixelHeight){canvas.width=pixelWidth;canvas.height=pixelHeight}const g=canvas.getContext("2d");g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,rect.width,rect.height);if(!handActive()){const s=state.spatial||{},h=s.hand||{},label=!s.available?"HAND CONTROL UNAVAILABLE":!s.enabled?"HAND OFF · SPATIAL DISABLED":!h.configured?"HAND OFF · CONFIG":"HAND INITIALIZING";g.font="11px ui-monospace";const tw=g.measureText(label).width;g.fillStyle="rgba(5,7,8,.72)";g.fillRect(7,7,tw+12,20);g.fillStyle="#84919b";g.fillText(label,13,21);return}const hand=overlayHand(),width=Number(hand.image_width||0),height=Number(hand.eye_height||0),gap=frameDelta(hand),stale=Math.abs(gap)>5;if(!width||!height)return;const imageHands=hand.image_hands||{left:[],right:[]},groups=[imageHands.left||[],imageHands.right||[]];groups.forEach((list,eye)=>list.forEach(item=>{const color=item.handedness==="left"?HAND_COLORS[0]:HAND_COLORS[1],P=p=>overlayProject(p,eye,width,height,rect.width,rect.height);drawSkeleton(g,item.landmarks||[],color,P);const first=(item.landmarks||[])[0];if(first){const p=P(first);g.fillStyle=color;g.font="10px ui-monospace";g.fillText((item.handedness||"hand").toUpperCase()+" "+fmt(item.confidence,2),p[0]+5,p[1]-5)}}));const label=stale?"HAND STALE · Δ "+(gap>=0?"+":"")+gap+"f":"HAND "+fmt(hand.rate_hz,1)+" Hz · "+fmt(hand.processing_ms,0)+" ms · Δ "+(gap>=0?"+":"")+gap+"f";g.font="11px ui-monospace";const tw=g.measureText(label).width;g.fillStyle="rgba(5,7,8,.72)";g.fillRect(7,7,tw+12,20);g.fillStyle=stale?"#f2b84b":"#b8f0ca";g.fillText(label,13,21)}
async function fetchSystem(){try{const [health,capture,spatial]=await Promise.all([getJson("/health"),getJson("/api/status"),getJson("/api/spatial/status")]);state.health=health;state.capture=capture;applySpatial(spatial);setChip($("captureChip"),!!health.live,"CAPTURE "+(health.live?"LIVE":"STALE"));setChip($("recordChip"),!!capture.recording,capture.recording?"RECORDING":"STANDBY",true);$("recordBtn").className="btn record "+(capture.recording?"active":"");$("recordBtn").textContent=capture.recording?"Stop recording":"Start recording";setText("streamState",health.live?((health.image_space==="stereo_rectified"?"RECTIFIED · ":"")+"LIVE / "+fmt(health.source_fps,1)+" Hz"):"NO SENSOR");setText("statusText",capture.healthy===false?"FAULT":state.spatial.enabled&&state.spatial.healthy===false?"ALGORITHM FAULT":health.live?"Nominal":"Waiting");setText("cameraResolution",health.source_width?health.source_width+" x "+Math.round(health.source_height/2):"--");setText("cameraFps",health.source_fps?fmt(health.source_fps,1)+" Hz":"--");setText("frameTimestamp",health.sensor_timestamp_ns||"--");setText("frames",capture.images_written??"--");setText("frameDrops","drop "+(capture.image_drops??"--"));setText("footerFrame",health.stream_sequence||"--");setText("footerState",capture.session?"session "+capture.session:"preview only")}catch(e){setText("statusText","LINK ERROR");setText("footerState","preview service unavailable")}}
async function systemLoop(){await fetchSystem();setTimeout(systemLoop,500)}
async function calibrationLoop(){try{applyCalibration(await getJson("/api/calibration"))}catch(e){}setTimeout(calibrationLoop,30000)}
function applyImu(imu){if(imu.available)state.imu=imu;setText("imuDisplayRate",imu.rate_hz?"30 Hz display / "+fmt(imu.rate_hz,0)+" Hz source":"30 Hz display");setText("footerImuRate",imu.rate_hz?fmt(imu.rate_hz,0)+" Hz":"--")}
function applyFrame(frame){state.displayFrameSequence=Number(frame.stream_sequence||0)}
function applyHand(hand){if(!handActive())return;if(hand.available===false){setText("handCount","INIT");setText("handPerf","initializing");return}state.hands=hand;state.handHistory.push(hand);if(state.handHistory.length>24)state.handHistory.shift();const hands=hand.hands||[];if(hands.length){state.spatialHands=filterSpatialHands(hands,Number(hand.image_timestamp_ns||0)/1e9);state.spatialHandFrame=Number(hand.frame_sequence||0)}const detector=hand.detector_ran===false?"track":"D "+fmt(hand.detector_ms,0)+" ms";setText("handCount",hands.length);setText("handPerf",fmt(hand.rate_hz,1)+" Hz · "+detector+" / R "+fmt(hand.rectification_ms,0)+" / L "+fmt(hand.landmark_ms,0)+" ms");setText("footerHand",hands.length)}
function applyPose(data){if(!vioActive())return;state.pose=data.pose||{available:false};state.vio=data.vio||{available:false};setText("vioLatency",state.vio.available?fmt(state.vio.latest_ms,1)+" ms":"INIT");setText("vioAverage",state.vio.available?"avg "+fmt(state.vio.average_ms,1)+" ms":"initializing")}
const events=new EventSource("/events");events.addEventListener("imu",event=>{try{applyImu(JSON.parse(event.data))}catch(e){}});events.addEventListener("frame",event=>{try{applyFrame(JSON.parse(event.data))}catch(e){}});events.addEventListener("hand",event=>{try{applyHand(JSON.parse(event.data))}catch(e){}});events.addEventListener("pose",event=>{try{applyPose(JSON.parse(event.data))}catch(e){}});
async function trajectoryLoop(){if(vioActive()){try{state.traj=await getJson("/vio/trajectory")}catch(e){}}else state.traj={points:[]};setTimeout(trajectoryLoop,250)}
function animate(){for(const key of ["gyro","accel","rpy"]){const target=state.imu[key]||[0,0,0],shown=state.displayImu[key];for(let i=0;i<3;i++)shown[i]+=0.32*(Number(target[i]||0)-shown[i])}updateBars(gyroUi,state.displayImu.gyro,4);updateBars(accelUi,state.displayImu.accel,12);drawAttitude(state.displayImu.rpy);drawVio();drawScene();drawOverlay();requestAnimationFrame(animate)}
$("recordBtn").onclick=async()=>{const route=state.capture.recording?"/api/recording/stop":"/api/recording/start";$("recordBtn").disabled=true;try{await getJson(route,{method:"POST"});await fetchSystem()}finally{$("recordBtn").disabled=false}};
$("spatialBtn").onclick=async()=>{const s=state.spatial||{},route=s.enabled?(s.healthy===false?"/api/spatial/restart":"/api/spatial/stop"):"/api/spatial/start";$("spatialBtn").disabled=true;try{applySpatial(await getJson(route,{method:"POST"}));await fetchSystem()}finally{$("spatialBtn").disabled=false}};
$("captureBtn").onclick=async()=>{if(confirm("Stop capture service?")){await getJson("/api/capture/stop",{method:"POST"});$("captureBtn").disabled=true}};
calibrationLoop();systemLoop();trajectoryLoop();requestAnimationFrame(animate);
</script>
</body>
</html>
)FAY";
        std::string page = kPage;
        const std::string body_tag = "<body>";
        const std::string body_with_mode = "<body class=\"ui-" + options.ui_mode + "\">";
        const std::size_t body_position = page.find(body_tag);
        if (body_position != std::string::npos) page.replace(body_position, body_tag.size(), body_with_mode);
        std::ostringstream response;
        response << "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nContent-Length: "
                 << page.size() << "\r\nConnection: close\r\n\r\n" << page;
        (void)send_text(socket_fd, response.str());
    } else {
        (void)send_text(socket_fd, "HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
    }
    close_client();
}

int open_listener(int port) {
    const int socket_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (socket_fd < 0) {
        return -1;
    }
    int reuse = 1;
    (void)::setsockopt(socket_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    address.sin_port = htons(static_cast<std::uint16_t>(port));
    if (::bind(socket_fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0 ||
        ::listen(socket_fd, 8) != 0) {
        (void)::close(socket_fd);
        return -1;
    }
    return socket_fd;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);

        fay_capture::PreviewReader reader(options.shm_name);
        std::string error;
        if (!reader.open(error)) {
            std::cerr << "Cannot open " << options.shm_name << ": " << error
                      << "\nStart fay_capture with --preview-shm " << options.shm_name << " first.\n";
            return EXIT_FAILURE;
        }
        std::shared_ptr<fay_capture::StereoRectifier> rectifier;
        if (!options.calibration_path.empty()) {
            rectifier = std::make_shared<fay_capture::StereoRectifier>();
            if (!rectifier->load(options.calibration_path, error)) {
                std::cerr << "Cannot load preview calibration: " << error
                          << "; serving source fisheye frames.\n";
                rectifier.reset();
            }
        }
        auto cache = std::make_shared<JpegCache>(
            reader, options, options.rectify_preview ? rectifier : nullptr);
        cache->start();
        auto imu_monitor = std::make_shared<ImuMonitor>(options.imu_shm_name);
        imu_monitor->start();
        const int listener = open_listener(options.port);
        if (listener < 0) {
            std::cerr << "Cannot listen on port " << options.port << '\n';
            return EXIT_FAILURE;
        }
        std::cout << "Preview ready at http://0.0.0.0:" << options.port << "/\n";
        std::atomic<int> active_clients{0};
        while (!g_stop.load(std::memory_order_relaxed)) {
            fd_set read_set;
            FD_ZERO(&read_set);
            FD_SET(listener, &read_set);
            timeval timeout{1, 0};
            const int ready = ::select(listener + 1, &read_set, nullptr, nullptr, &timeout);
            if (ready <= 0) {
                continue;
            }
            const int client = ::accept(listener, nullptr, nullptr);
            if (client < 0) {
                continue;
            }
            if (active_clients.load(std::memory_order_relaxed) >= 12) {
                (void)send_text(client, "HTTP/1.1 503 Busy\r\nConnection: close\r\n\r\n");
                (void)::close(client);
                continue;
            }
            active_clients.fetch_add(1, std::memory_order_relaxed);
            std::thread(serve_client, client, cache, imu_monitor, rectifier, options,
                        std::ref(active_clients)).detach();
        }
        (void)::close(listener);
        imu_monitor->stop();
        cache->stop();
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
