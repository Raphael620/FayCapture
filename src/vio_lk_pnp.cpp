#include <atomic>
#include <algorithm>
#include <chrono>
#include <cmath>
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

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include "fay_capture/vio_input_shm.hpp"
#include "fay_capture/vio_runtime_status.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) { g_stop.store(true, std::memory_order_relaxed); }

constexpr std::int64_t kCameraToImuOffsetNs = -3'809'000LL;
constexpr int kRectifiedWidth = 320;
constexpr int kRectifiedHeight = 200;
constexpr double kRectifiedFx = 115.75;
constexpr double kRectifiedFy = 115.75;
constexpr double kRectifiedCx = 159.5;
constexpr double kRectifiedCy = 99.5;

struct Options {
    std::string shm_name = "/fay_capture_vio";
    std::filesystem::path settings_path;
    std::filesystem::path trajectory_path = "/tmp/fay_lk_pnp_trajectory.csv";
    std::filesystem::path status_path = "/tmp/fay_lk_pnp_status.json";
    int status_interval_ms = 1000;
};

void usage(const char* executable) {
    std::cout << "Usage: " << executable << " --settings PATH [options]\n"
              << "  --shm NAME              VIO input shared memory (default: /fay_capture_vio)\n"
              << "  --settings PATH         Factory KB4 stereo YAML / ORB settings YAML\n"
              << "  --trajectory PATH       Live CSV pose output\n"
              << "  --status PATH           Live timing JSON\n"
              << "  --status-interval MS    Console/status period (default: 1000)\n";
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
        else if (argument == "--settings") options.settings_path = next();
        else if (argument == "--trajectory") options.trajectory_path = next();
        else if (argument == "--status") options.status_path = next();
        else if (argument == "--status-interval") options.status_interval_ms = std::stoi(next());
        else if (argument == "-h" || argument == "--help") { usage(argv[0]); std::exit(EXIT_SUCCESS); }
        else throw std::runtime_error("unknown argument: " + argument);
    }
    if (options.settings_path.empty() || options.status_interval_ms < 100) {
        throw std::runtime_error("--settings and a status interval of at least 100 ms are required");
    }
    return options;
}

struct Kb4Camera {
    double fx = 0.0;
    double fy = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double k1 = 0.0;
    double k2 = 0.0;
    double k3 = 0.0;
    double k4 = 0.0;
};

double read_scalar(const cv::FileStorage& storage, const char* name) {
    const cv::FileNode node = storage[name];
    if (node.empty()) throw std::runtime_error(std::string("missing calibration key: ") + name);
    return static_cast<double>(node.real());
}

Kb4Camera load_camera(const cv::FileStorage& storage, const std::string& prefix) {
    return {read_scalar(storage, (prefix + ".fx").c_str()),
            read_scalar(storage, (prefix + ".fy").c_str()),
            read_scalar(storage, (prefix + ".cx").c_str()),
            read_scalar(storage, (prefix + ".cy").c_str()),
            read_scalar(storage, (prefix + ".k1").c_str()),
            read_scalar(storage, (prefix + ".k2").c_str()),
            read_scalar(storage, (prefix + ".k3").c_str()),
            read_scalar(storage, (prefix + ".k4").c_str())};
}

bool kb4_project(const Kb4Camera& camera, const cv::Vec3d& ray, cv::Point2f& pixel) {
    const double radial = std::hypot(ray[0], ray[1]);
    if (radial < 1.0e-12) {
        pixel = cv::Point2f(static_cast<float>(camera.cx), static_cast<float>(camera.cy));
        return ray[2] > 0.0;
    }
    const double theta = std::atan2(radial, ray[2]);
    const double theta2 = theta * theta;
    const double distorted = theta * (1.0 + theta2 * (camera.k1 + theta2 *
        (camera.k2 + theta2 * (camera.k3 + theta2 * camera.k4))));
    pixel = cv::Point2f(static_cast<float>(camera.fx * distorted * ray[0] / radial + camera.cx),
                        static_cast<float>(camera.fy * distorted * ray[1] / radial + camera.cy));
    return pixel.x >= 0.0F && pixel.y >= 0.0F && pixel.x < 640.0F && pixel.y < 400.0F;
}

struct Rectifier {
    cv::Mat left_map_x;
    cv::Mat left_map_y;
    cv::Mat right_map_x;
    cv::Mat right_map_y;
    cv::Matx33d camera_matrix{kRectifiedFx, 0.0, kRectifiedCx,
                              0.0, kRectifiedFy, kRectifiedCy,
                              0.0, 0.0, 1.0};
    double baseline_m = 0.0;

    Rectifier(const Kb4Camera& left, const Kb4Camera& right, const cv::Matx33d& right_to_left,
              double baseline)
        : left_map_x(kRectifiedHeight, kRectifiedWidth, CV_32FC1),
          left_map_y(kRectifiedHeight, kRectifiedWidth, CV_32FC1),
          right_map_x(kRectifiedHeight, kRectifiedWidth, CV_32FC1),
          right_map_y(kRectifiedHeight, kRectifiedWidth, CV_32FC1), baseline_m(baseline) {
        const cv::Matx33d left_to_right = right_to_left.t();
        for (int row = 0; row < kRectifiedHeight; ++row) {
            for (int column = 0; column < kRectifiedWidth; ++column) {
                const cv::Vec3d ray((static_cast<double>(column) - kRectifiedCx) / kRectifiedFx,
                                    (static_cast<double>(row) - kRectifiedCy) / kRectifiedFy, 1.0);
                cv::Point2f left_pixel{};
                cv::Point2f right_pixel{};
                const bool left_valid = kb4_project(left, ray, left_pixel);
                const bool right_valid = kb4_project(right, left_to_right * ray, right_pixel);
                left_map_x.at<float>(row, column) = left_valid ? left_pixel.x : -1.0F;
                left_map_y.at<float>(row, column) = left_valid ? left_pixel.y : -1.0F;
                right_map_x.at<float>(row, column) = right_valid ? right_pixel.x : -1.0F;
                right_map_y.at<float>(row, column) = right_valid ? right_pixel.y : -1.0F;
            }
        }
    }

    void rectify(const fay_capture::VioInputFrame& frame, cv::Mat& left, cv::Mat& right) const {
        const std::size_t eye_bytes = static_cast<std::size_t>(frame.metadata.width) *
                                      (frame.metadata.height / 2U);
        const cv::Mat source_left(static_cast<int>(frame.metadata.height / 2U),
                                  static_cast<int>(frame.metadata.width), CV_8UC1,
                                  const_cast<std::uint8_t*>(frame.pixels.data()));
        const cv::Mat source_right(static_cast<int>(frame.metadata.height / 2U),
                                   static_cast<int>(frame.metadata.width), CV_8UC1,
                                   const_cast<std::uint8_t*>(frame.pixels.data() + eye_bytes));
        cv::remap(source_left, left, left_map_x, left_map_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
        cv::remap(source_right, right, right_map_x, right_map_y, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    }
};

class AttitudeEstimator {
public:
    void update(const fay_capture::ImuSample& sample, double dt) {
        dt = std::clamp(dt, 0.0002, 0.02);
        cv::Vec3d gyro(sample.gyro[0], sample.gyro[1], sample.gyro[2]);
        if (!bias_locked_) {
            bias_sum_ += gyro;
            ++bias_samples_;
            if (bias_samples_ >= 200) {
                gyro_bias_ = bias_sum_ * (1.0 / static_cast<double>(bias_samples_));
                bias_locked_ = true;
            }
        }
        gyro -= bias_locked_ ? gyro_bias_ : bias_sum_ * (1.0 / std::max(1, bias_samples_));
        const cv::Vec3d acc(sample.acc[0], sample.acc[1], sample.acc[2]);
        const double magnitude = cv::norm(acc);
        double acc_roll = roll_;
        double acc_pitch = pitch_;
        if (magnitude > 0.5) {
            const cv::Vec3d unit = acc * (1.0 / magnitude);
            acc_roll = std::atan2(unit[1], unit[2]);
            acc_pitch = std::atan2(-unit[0], std::hypot(unit[1], unit[2]));
        }
        const double safe_cos = std::max(std::abs(std::cos(pitch_)), 0.01);
        const double d_roll = gyro[0] + gyro[1] * std::sin(roll_) * std::tan(pitch_) +
                              gyro[2] * std::cos(roll_) * std::tan(pitch_);
        const double d_pitch = gyro[1] * std::cos(roll_) - gyro[2] * std::sin(roll_);
        const double d_yaw = (gyro[1] * std::sin(roll_) + gyro[2] * std::cos(roll_)) / safe_cos;
        roll_ = 0.98 * (roll_ + d_roll * dt) + 0.02 * acc_roll;
        pitch_ = 0.98 * (pitch_ + d_pitch * dt) + 0.02 * acc_pitch;
        yaw_ += d_yaw * dt;
    }

    [[nodiscard]] cv::Matx33d rotation() const {
        const double cr = std::cos(roll_);
        const double sr = std::sin(roll_);
        const double cp = std::cos(pitch_);
        const double sp = std::sin(pitch_);
        const double cy = std::cos(yaw_);
        const double sy = std::sin(yaw_);
        return {cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy,
                cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy,
                -sp, sr * cp, cr * cp};
    }

private:
    double roll_ = 0.0;
    double pitch_ = 0.0;
    double yaw_ = 0.0;
    cv::Vec3d bias_sum_{};
    cv::Vec3d gyro_bias_{};
    int bias_samples_ = 0;
    bool bias_locked_ = false;
};

void detect_and_triangulate(const cv::Mat& left, const cv::Mat& right, double baseline,
                            std::vector<cv::Point2f>& points, std::vector<cv::Point3f>& points3d) {
    std::vector<cv::Point2f> candidates;
    cv::goodFeaturesToTrack(left, candidates, 100, 0.012, 8.0, cv::noArray(), 5);
    points.clear();
    points3d.clear();
    constexpr int kHalfPatch = 2;
    constexpr int kMaximumDisparity = 48;
    for (const cv::Point2f& candidate : candidates) {
        const int x = cvRound(candidate.x);
        const int y = cvRound(candidate.y);
        if (y < kHalfPatch || y >= left.rows - kHalfPatch || x < kMaximumDisparity + kHalfPatch ||
            x >= left.cols - kHalfPatch) continue;
        const cv::Mat reference = left(cv::Rect(x - kHalfPatch, y - kHalfPatch, 5, 5));
        double best_cost = std::numeric_limits<double>::max();
        int best_disparity = 0;
        for (int disparity = 1; disparity <= kMaximumDisparity; ++disparity) {
            const double cost = cv::norm(reference,
                right(cv::Rect(x - disparity - kHalfPatch, y - kHalfPatch, 5, 5)), cv::NORM_L1);
            if (cost < best_cost) {
                best_cost = cost;
                best_disparity = disparity;
            }
        }
        if (best_disparity == 0 || best_cost > 1800.0) continue;
        const double depth = std::min(30.0, kRectifiedFx * baseline / best_disparity);
        points.push_back(candidate);
        points3d.emplace_back(static_cast<float>((candidate.x - kRectifiedCx) * depth / kRectifiedFx),
                              static_cast<float>((candidate.y - kRectifiedCy) * depth / kRectifiedFy),
                              static_cast<float>(depth));
    }
}

bool update_position(const cv::Mat& previous, const cv::Mat& current,
                     const std::vector<cv::Point2f>& previous_points,
                     const std::vector<cv::Point3f>& previous_points3d,
                     const cv::Matx33d& camera_to_imu, const AttitudeEstimator& attitude,
                     cv::Vec3d& position, int& inliers) {
    inliers = 0;
    if (previous.empty() || previous_points.size() < 8U ||
        previous_points.size() != previous_points3d.size()) return false;
    std::vector<cv::Point2f> current_points;
    std::vector<unsigned char> status;
    std::vector<float> error;
    cv::calcOpticalFlowPyrLK(previous, current, previous_points, current_points, status, error,
                             cv::Size(21, 21), 3,
                             cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.001));
    std::vector<cv::Point2f> image_points;
    std::vector<cv::Point3f> object_points;
    for (std::size_t index = 0; index < status.size(); ++index) {
        if (status[index] != 0U && current_points[index].x >= 0.0F &&
            current_points[index].x < static_cast<float>(current.cols) && current_points[index].y >= 0.0F &&
            current_points[index].y < static_cast<float>(current.rows)) {
            image_points.push_back(current_points[index]);
            object_points.push_back(previous_points3d[index]);
        }
    }
    if (image_points.size() < 8U) return false;
    cv::Mat rvec;
    cv::Mat tvec;
    cv::Mat pnp_inliers;
    const cv::Matx33d camera(kRectifiedFx, 0.0, kRectifiedCx, 0.0, kRectifiedFy, kRectifiedCy, 0.0, 0.0, 1.0);
    if (!cv::solvePnPRansac(object_points, image_points, camera, cv::noArray(), rvec, tvec, false,
                            80, 3.0, 0.97, pnp_inliers, cv::SOLVEPNP_EPNP) || pnp_inliers.rows < 7) {
        return false;
    }
    cv::Mat rotation;
    cv::Rodrigues(rvec, rotation);
    const cv::Mat delta = -rotation.t() * tvec;
    const cv::Vec3d camera_delta(delta.at<double>(0), delta.at<double>(1), delta.at<double>(2));
    cv::Vec3d world_delta = attitude.rotation() * (camera_to_imu * camera_delta);
    const double magnitude = cv::norm(world_delta);
    double alpha = magnitude < 0.001 ? 0.05 : 0.85;
    if (magnitude > 2.0) {
        world_delta *= 2.0 / magnitude;
        alpha = 0.3;
    }
    position += alpha * world_delta;
    inliers = pnp_inliers.rows;
    return true;
}

cv::Vec4d quaternion_from_rotation(const cv::Matx33d& matrix) {
    const double trace = matrix(0, 0) + matrix(1, 1) + matrix(2, 2);
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
    if (trace > 0.0) {
        const double scale = std::sqrt(trace + 1.0) * 2.0;
        w = 0.25 * scale; x = (matrix(2, 1) - matrix(1, 2)) / scale;
        y = (matrix(0, 2) - matrix(2, 0)) / scale; z = (matrix(1, 0) - matrix(0, 1)) / scale;
    } else if (matrix(0, 0) > matrix(1, 1) && matrix(0, 0) > matrix(2, 2)) {
        const double scale = std::sqrt(1.0 + matrix(0, 0) - matrix(1, 1) - matrix(2, 2)) * 2.0;
        w = (matrix(2, 1) - matrix(1, 2)) / scale; x = 0.25 * scale;
        y = (matrix(0, 1) + matrix(1, 0)) / scale; z = (matrix(0, 2) + matrix(2, 0)) / scale;
    } else if (matrix(1, 1) > matrix(2, 2)) {
        const double scale = std::sqrt(1.0 + matrix(1, 1) - matrix(0, 0) - matrix(2, 2)) * 2.0;
        w = (matrix(0, 2) - matrix(2, 0)) / scale; x = (matrix(0, 1) + matrix(1, 0)) / scale;
        y = 0.25 * scale; z = (matrix(1, 2) + matrix(2, 1)) / scale;
    } else {
        const double scale = std::sqrt(1.0 + matrix(2, 2) - matrix(0, 0) - matrix(1, 1)) * 2.0;
        w = (matrix(1, 0) - matrix(0, 1)) / scale; x = (matrix(0, 2) + matrix(2, 0)) / scale;
        y = (matrix(1, 2) + matrix(2, 1)) / scale; z = 0.25 * scale;
    }
    return {x, y, z, w};
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);
        cv::FileStorage settings(options.settings_path.string(), cv::FileStorage::READ);
        if (!settings.isOpened()) throw std::runtime_error("cannot open settings: " + options.settings_path.string());
        const Kb4Camera left_camera = load_camera(settings, "Camera1");
        const Kb4Camera right_camera = load_camera(settings, "Camera2");
        const cv::Mat transform = settings["Stereo.T_c1_c2"].mat();
        const cv::Mat camera_to_imu_mat = settings["IMU.T_b_c1"].mat();
        if (transform.rows != 4 || transform.cols != 4 || camera_to_imu_mat.rows != 4 ||
            camera_to_imu_mat.cols != 4) throw std::runtime_error("expected 4x4 stereo and camera-IMU transforms");
        cv::Matx33d right_to_left{};
        cv::Matx33d camera_to_imu{};
        cv::Vec3d baseline_translation{};
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                right_to_left(row, column) = transform.at<float>(row, column);
                camera_to_imu(row, column) = camera_to_imu_mat.at<float>(row, column);
            }
            baseline_translation[row] = transform.at<float>(row, 3);
        }
        const Rectifier rectifier(left_camera, right_camera, right_to_left, cv::norm(baseline_translation));
        fay_capture::VioInputReader reader(options.shm_name);
        std::string error;
        if (!reader.open(error)) throw std::runtime_error(error + "; start fay_capture with --vio-shm first");
        if (reader.image_width() != 640U || reader.eye_height() != 400U) {
            throw std::runtime_error("LK-PnP adapter currently requires the factory 640x400 VIO stream");
        }
        std::ofstream trajectory(options.trajectory_path, std::ios::out | std::ios::trunc);
        if (!trajectory.is_open()) throw std::runtime_error("cannot open trajectory output");
        trajectory << "timestamp_ns,px,py,pz,qx,qy,qz,qw\n";

        AttitudeEstimator attitude;
        cv::Mat previous_left;
        std::vector<cv::Point2f> previous_points;
        std::vector<cv::Point3f> previous_points3d;
        cv::Vec3d position{};
        cv::Vec3d trajectory_origin{};
        bool trajectory_origin_set = false;
        std::optional<fay_capture::ImuSample> pending_imu;
        std::int64_t last_imu_ns = std::numeric_limits<std::int64_t>::min();
        std::uint64_t frame_skipped = 0;
        std::uint64_t imu_skipped = 0;
        std::uint64_t frames_processed = 0;
        std::uint64_t poses_written = 0;
        std::uint64_t nonmonotonic_imu = 0;
        double latest_ms = 0.0;
        double average_ms = 0.0;
        auto last_status = std::chrono::steady_clock::now();

        while (!g_stop.load(std::memory_order_relaxed)) {
            fay_capture::VioInputFrame frame;
            if (!reader.read_next_frame(frame, frame_skipped)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            const auto started = std::chrono::steady_clock::now();
            const std::int64_t frame_time_ns = static_cast<std::int64_t>(frame.metadata.sensor_timestamp_ns) +
                                               kCameraToImuOffsetNs;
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
                if (imu_time_ns <= last_imu_ns) {
                    ++nonmonotonic_imu;
                    continue;
                }
                const double dt = last_imu_ns == std::numeric_limits<std::int64_t>::min() ? 1.0 / 1000.0 :
                    static_cast<double>(imu_time_ns - last_imu_ns) * 1.0e-9;
                attitude.update(imu, dt);
                last_imu_ns = imu_time_ns;
            }
            cv::Mat left;
            cv::Mat right;
            rectifier.rectify(frame, left, right);
            int inliers = 0;
            const bool pose_updated = update_position(previous_left, left, previous_points,
                                                       previous_points3d, camera_to_imu, attitude,
                                                       position, inliers);
            detect_and_triangulate(left, right, rectifier.baseline_m, previous_points, previous_points3d);
            previous_left = std::move(left);
            ++frames_processed;
            latest_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
            average_ms = frames_processed == 1U ? latest_ms : 0.95 * average_ms + 0.05 * latest_ms;
            if (pose_updated) {
                if (!trajectory_origin_set) {
                    trajectory_origin = position;
                    trajectory_origin_set = true;
                }
                const cv::Vec3d displayed_position = position - trajectory_origin;
                const cv::Vec4d quaternion = quaternion_from_rotation(attitude.rotation());
                trajectory << frame_time_ns << ',' << std::setprecision(12) << displayed_position[0] << ','
                           << displayed_position[1] << ',' << displayed_position[2] << ',' << quaternion[0] << ','
                           << quaternion[1] << ','
                           << quaternion[2] << ',' << quaternion[3] << '\n';
                ++poses_written;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now - last_status >= std::chrono::milliseconds(options.status_interval_ms)) {
                trajectory.flush();
                fay_capture::write_vio_runtime_status(options.status_path, {
                    "LK-PnP stereo", frames_processed, poses_written, frame_skipped, latest_ms, average_ms});
                std::cerr << "LK-PnP: frames=" << frames_processed << " (skipped=" << frame_skipped
                          << ") poses=" << poses_written << " inliers=" << inliers << " imu-skipped="
                          << imu_skipped << " nonmonotonic=" << nonmonotonic_imu << " process=" << latest_ms
                          << "ms avg=" << average_ms << "ms\n";
                last_status = now;
            }
        }
        trajectory.flush();
        fay_capture::write_vio_runtime_status(options.status_path, {
            "LK-PnP stereo", frames_processed, poses_written, frame_skipped, latest_ms, average_ms});
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        usage(argv[0]);
        return EXIT_FAILURE;
    }
}
