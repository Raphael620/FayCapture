#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "fay_capture/preview_shm.hpp"
#include "fay_capture/hand_model.hpp"
#include "fay_capture/stereo_rectifier.hpp"

namespace {

std::atomic<bool> g_stop{false};

void signal_handler(int) {
    g_stop.store(true, std::memory_order_relaxed);
}

struct Options {
    std::string shm_name = "/fay_capture_preview";
    std::filesystem::path detector_path;
    std::filesystem::path landmark_path;
    std::filesystem::path anchors_path;
    std::filesystem::path calibration_path;
    std::filesystem::path output_path;
    std::filesystem::path status_path = "/tmp/fay_hand_status.json";
    double maximum_fps = 20.0;
    float detector_threshold = 0.40F;
    float presence_threshold = 0.45F;
    std::uint32_t detector_interval = 5U;
};

struct Letterbox {
    cv::Mat pixels;
    float scale = 1.0F;
    float pad_x = 0.0F;
    float pad_y = 0.0F;
};

struct PalmRegion {
    float score = 0.0F;
    float center_x = 0.0F;
    float center_y = 0.0F;
    float side = 0.0F;
    cv::Rect2f detector_box;
    float rotation_degrees = 0.0F;
    std::array<cv::Point2f, 7> detector_keypoints{};
};

struct Hand2d {
    std::array<cv::Point2f, 21> points{};
    std::array<cv::Vec3f, 21> world_points{};
    cv::Rect2f detector_box;
    float detector_score = 0.0F;
    float presence = 0.0F;
    float right_hand_score = 0.0F;
    bool world_points_metric = false;
};

struct HandPerformance {
    double rectification_ms = 0.0;
    double detector_ms = 0.0;
    double landmark_ms = 0.0;
    double geometry_ms = 0.0;
    double processing_ms = 0.0;
    double rate_hz = 0.0;
    std::size_t detector_candidates_left = 0;
    std::size_t detector_candidates_right = 0;
    std::size_t landmark_inferences = 0;
    bool detector_ran = true;
};

struct StereoHand {
    std::size_t left_index = 0;
    std::size_t right_index = 0;
    std::array<cv::Vec3d, 21> points{};
    std::array<bool, 21> valid{};
    std::size_t valid_count = 0;
    std::size_t stereo_valid_count = 0;
    double mean_ray_error_m = 0.0;
    double shape_error_m = std::numeric_limits<double>::infinity();
    double model_span_m = 0.0;
    double cost = 0.0;
    double right_hand_score = 0.5;
    std::uint32_t track_id = 0U;
    bool right_handed = false;
    bool shape_valid = false;
    bool model_fitted = false;
};

Options parse_options(int argc, char** argv) {
    Options options;
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        const auto next = [&]() -> std::string {
            if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
            return argv[++index];
        };
        if (argument == "--shm") options.shm_name = next();
        else if (argument == "--detector") options.detector_path = next();
        else if (argument == "--landmark") options.landmark_path = next();
        else if (argument == "--anchors") options.anchors_path = next();
        else if (argument == "--calib") options.calibration_path = next();
        else if (argument == "--output") options.output_path = next();
        else if (argument == "--status") options.status_path = next();
        else if (argument == "--max-fps") options.maximum_fps = std::stod(next());
        else if (argument == "--detector-threshold") options.detector_threshold = std::stof(next());
        else if (argument == "--presence-threshold") options.presence_threshold = std::stof(next());
        else if (argument == "--detector-interval") {
            options.detector_interval = static_cast<std::uint32_t>(std::stoul(next()));
        }
        else if (argument == "-h" || argument == "--help") {
            std::cout << "Usage: " << argv[0]
                      << " --detector MODEL --landmark MODEL --calib YAML [options]\n"
                      << "  --shm NAME              Full-resolution latest-frame shared memory\n"
                      << "  --output FILE           Optional timestamped JSONL recording\n"
                      << "  --anchors FILE          MediaPipe palm anchors (.npy) for ONNX\n"
                      << "  --status FILE           Atomic live JSON (default: /tmp/fay_hand_status.json)\n"
                      << "  --max-fps FPS           Processing cap (default: 20)\n"
                      << "  --detector-interval N   Detect every N tracked frames (default: 5)\n";
            std::exit(EXIT_SUCCESS);
        } else {
            throw std::runtime_error("unknown argument: " + argument);
        }
    }
    if (options.detector_path.empty() || options.landmark_path.empty() ||
        options.calibration_path.empty() || options.maximum_fps <= 0.0 ||
        options.detector_interval == 0U ||
        options.detector_threshold <= 0.0F || options.detector_threshold >= 1.0F ||
        options.presence_threshold <= 0.0F || options.presence_threshold >= 1.0F) {
        throw std::runtime_error("models, calibration, and valid thresholds are required");
    }
    return options;
}

Letterbox letterbox_rgb(const cv::Mat& bgr, int width, int height) {
    Letterbox result;
    const float scale = std::min(static_cast<float>(width) / static_cast<float>(bgr.cols),
                                 static_cast<float>(height) / static_cast<float>(bgr.rows));
    const int resized_width = std::max(1, static_cast<int>(std::lround(bgr.cols * scale)));
    const int resized_height = std::max(1, static_cast<int>(std::lround(bgr.rows * scale)));
    cv::Mat resized;
    cv::resize(bgr, resized, {resized_width, resized_height}, 0.0, 0.0, cv::INTER_AREA);
    const int left = (width - resized_width) / 2;
    const int right = width - resized_width - left;
    const int top = (height - resized_height) / 2;
    const int bottom = height - resized_height - top;
    cv::copyMakeBorder(resized, result.pixels, top, bottom, left, right,
                       cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::cvtColor(result.pixels, result.pixels, cv::COLOR_BGR2RGB);
    result.scale = scale;
    result.pad_x = static_cast<float>(left);
    result.pad_y = static_cast<float>(top);
    return result;
}

float sigmoid(float value) {
    value = std::clamp(value, -40.0F, 40.0F);
    return 1.0F / (1.0F + std::exp(-value));
}

float probability(float value) {
    return value >= 0.0F && value <= 1.0F ? value : sigmoid(value);
}

float intersection_over_union(const cv::Rect2f& first, const cv::Rect2f& second) {
    const cv::Rect2f intersection = first & second;
    const float joined = first.area() + second.area() - intersection.area();
    return joined > 0.0F ? intersection.area() / joined : 0.0F;
}

class PalmDecoder {
public:
    PalmDecoder() {
        for (const auto [stride, count] : {std::pair<int, int>{8, 2}, {16, 6}}) {
            const int grid = 192 / stride;
            for (int y = 0; y < grid; ++y) {
                for (int x = 0; x < grid; ++x) {
                    for (int anchor = 0; anchor < count; ++anchor) {
                        (void)anchor;
                        anchors_.push_back({(static_cast<float>(x) + 0.5F) / grid,
                                            (static_cast<float>(y) + 0.5F) / grid});
                    }
                }
            }
        }
    }

    bool load_onnx_anchors(const std::filesystem::path& path, std::string& error) {
        std::ifstream input(path, std::ios::binary);
        if (!input.is_open()) {
            error = "cannot open ONNX anchors: " + path.string();
            return false;
        }
        std::string bytes((std::istreambuf_iterator<char>(input)),
                          std::istreambuf_iterator<char>());
        if (bytes.size() < 16U || bytes.compare(0, 6, "\x93NUMPY", 6) != 0) {
            error = "invalid NumPy anchors header: " + path.string();
            return false;
        }
        if (bytes.size() < 10U) {
            error = "invalid NumPy anchors header";
            return false;
        }
        const std::uint16_t header_length = static_cast<std::uint16_t>(
            static_cast<unsigned char>(bytes[8]) |
            (static_cast<unsigned char>(bytes[9]) << 8U));
        const std::string header = bytes.substr(10U, header_length);
        const std::size_t shape_pos = header.find("'shape'");
        if (shape_pos == std::string::npos || header.find("2944", shape_pos) == std::string::npos) {
            error = "ONNX anchors must have shape 2944x4";
            return false;
        }
        const std::size_t data_start = 10U + header_length;
        if (data_start > bytes.size()) {
            error = "invalid NumPy anchors header length";
            return false;
        }
        if (bytes.size() < data_start + 2944U * 4U * sizeof(double)) {
            error = "truncated ONNX anchors";
            return false;
        }
        anchors_onnx_.clear();
        anchors_onnx_.reserve(2944U);
        for (std::size_t index = 0; index < 2944U; ++index) {
            double values[4]{};
            std::memcpy(values, bytes.data() + data_start + index * sizeof(values),
                        sizeof(values));
            anchors_onnx_.push_back({static_cast<float>(values[0]),
                                     static_cast<float>(values[1]),
                                     static_cast<float>(values[2]),
                                     static_cast<float>(values[3])});
        }
        onnx_ = true;
        return true;
    }

    std::vector<PalmRegion> decode(const std::vector<float>& regressions,
                                   const std::vector<float>& scores, float threshold,
                                   const Letterbox& transform, int source_width,
                                   int source_height) const {
        struct Candidate { PalmRegion region; };
        std::vector<Candidate> candidates;
        const std::size_t anchor_count = onnx_ ? anchors_onnx_.size() : anchors_.size();
        if (scores.size() != anchor_count || regressions.size() != anchor_count * 18U) {
            return {};
        }
        for (std::size_t index = 0; index < anchor_count; ++index) {
            const float score = sigmoid(scores[index]);
            if (score < threshold) continue;
            const float* value = regressions.data() + index * 18U;
            float center_x = 0.0F;
            float center_y = 0.0F;
            float box_width = 0.0F;
            float box_height = 0.0F;
            std::array<cv::Point2f, 7> keypoints{};
            if (onnx_) {
                const Anchor& anchor = anchors_onnx_[index];
                center_x = (value[0] / 256.0F) * anchor.width + anchor.center_x;
                center_y = (value[1] / 256.0F) * anchor.height + anchor.center_y;
                box_width = (value[2] / 256.0F) * anchor.width;
                box_height = (value[3] / 256.0F) * anchor.height;
                for (std::size_t point = 0; point < keypoints.size(); ++point) {
                    const std::size_t offset = 4U + point * 2U;
                    keypoints[point] = {
                        (value[offset] / 256.0F) * anchor.width + anchor.center_x,
                        (value[offset + 1U] / 256.0F) * anchor.height + anchor.center_y};
                }
                center_x *= 256.0F;
                center_y *= 256.0F;
                box_width *= 256.0F;
                box_height *= 256.0F;
                for (cv::Point2f& point : keypoints) {
                    point.x = (point.x * 256.0F - transform.pad_x) / transform.scale;
                    point.y = (point.y * 256.0F - transform.pad_y) / transform.scale;
                }
            } else {
                center_x = value[0] + anchors_[index].x * 192.0F;
                center_y = value[1] + anchors_[index].y * 192.0F;
                box_width = std::abs(value[2]);
                box_height = std::abs(value[3]);
            }
            const float x = (center_x - box_width * 0.5F - transform.pad_x) / transform.scale;
            const float y = (center_y - box_height * 0.5F - transform.pad_y) / transform.scale;
            const float width = box_width / transform.scale;
            const float height = box_height / transform.scale;
            cv::Rect2f box{x, y, width, height};
            box &= cv::Rect2f{0.0F, 0.0F, static_cast<float>(source_width),
                              static_cast<float>(source_height)};
            if (box.width < 4.0F || box.height < 4.0F) continue;
            float roi_x = box.x + box.width * 0.5F;
            float roi_y = box.y + box.height * 0.5F;
            float side = std::max(box.width, box.height) * 2.0F;
            float rotation = 0.0F;
            if (onnx_) {
                // MediaPipe detection2roi: use the detector wrist and middle
                // finger-base keypoints to rotate and enlarge the landmark ROI.
                roi_x = box.x + box.width * 0.5F;
                roi_y = box.y + box.height * 0.5F - 0.5F * box.width;
                side = box.width * 2.6F;
                const cv::Point2f wrist = keypoints[0];
                const cv::Point2f middle = keypoints[2];
                rotation = static_cast<float>(std::atan2(wrist.y - middle.y,
                                                         wrist.x - middle.x) * 180.0 / CV_PI - 90.0);
                while (rotation > 180.0F) rotation -= 360.0F;
                while (rotation < -180.0F) rotation += 360.0F;
            }
            PalmRegion region{score, roi_x, roi_y, side, box, rotation};
            region.detector_keypoints = keypoints;
            candidates.push_back({region});
        }
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& left,
                                                            const Candidate& right) {
            return left.region.score > right.region.score;
        });
        std::vector<PalmRegion> result;
        for (const Candidate& candidate : candidates) {
            const bool overlaps = std::any_of(result.begin(), result.end(), [&](const PalmRegion& kept) {
                return intersection_over_union(candidate.region.detector_box, kept.detector_box) > 0.30F;
            });
            if (!overlaps) result.push_back(candidate.region);
            if (result.size() == 2U) break;
        }
        return result;
    }

private:
    struct Anchor { float center_x; float center_y; float width; float height; };
    std::vector<cv::Point2f> anchors_;
    std::vector<Anchor> anchors_onnx_;
    bool onnx_ = false;
};

std::vector<PalmRegion> detect_palms(const cv::Mat& image,
                                     fay_capture::HandModel& detector,
                                     const PalmDecoder& decoder,
                                     const Options& options, std::string& error) {
    const int input_size = static_cast<int>(detector.input_width());
    Letterbox detector_input = letterbox_rgb(image, input_size, input_size);
    std::vector<std::vector<float>> detector_output;
    if (!detector.infer(detector_input.pixels, detector_output, error) ||
        detector_output.size() != 2U) {
        return {};
    }
    std::size_t regression_index = detector_output[0].size() == 2016U * 18U ||
                                           detector_output[0].size() == 2944U * 18U ? 0U : 1U;
    const std::size_t score_index = 1U - regression_index;
    return decoder.decode(detector_output[regression_index], detector_output[score_index],
                          options.detector_threshold, detector_input,
                          image.cols, image.rows);
}

std::vector<Hand2d> run_landmarks(const cv::Mat& image,
                                  const std::vector<PalmRegion>& palms,
                                  fay_capture::HandModel& landmark,
                                  const Options& options, std::string& error) {
    std::vector<Hand2d> hands;
    for (const PalmRegion& palm : palms) {
        const double crop_side = std::max(8.0, static_cast<double>(palm.side));
        const double model_size = static_cast<double>(landmark.input_width());
        const double crop_scale = model_size / crop_side;
        const double radians = static_cast<double>(palm.rotation_degrees) * CV_PI / 180.0;
        const double alpha = crop_scale * std::cos(radians);
        const double beta = crop_scale * std::sin(radians);
        const cv::Matx23d source_to_crop{
            alpha, beta, model_size * 0.5 - alpha * palm.center_x - beta * palm.center_y,
            -beta, alpha, model_size * 0.5 + beta * palm.center_x - alpha * palm.center_y};
        cv::Matx23d crop_to_source{};
        cv::invertAffineTransform(source_to_crop, crop_to_source);
        cv::Mat crop;
        cv::warpAffine(image, crop, source_to_crop,
                       {static_cast<int>(model_size), static_cast<int>(model_size)}, cv::INTER_LINEAR,
                       cv::BORDER_CONSTANT, cv::Scalar::all(0));
        cv::cvtColor(crop, crop, cv::COLOR_BGR2RGB);
        std::vector<std::vector<float>> output;
        if (!landmark.infer(crop, output, error) || output.size() < 3U ||
            output[0].size() != 63U) {
            return {};
        }
        std::size_t presence_index = 1U;
        std::size_t handedness_index = 2U;
        if (landmark.is_onnx()) {
            // op11 model outputs are landmarks, lr, scores.
            handedness_index = 1U;
            presence_index = 2U;
        }
        if (output[presence_index].empty() || output[handedness_index].empty()) return {};
        const float presence = probability(output[presence_index][0]);
        if (presence < options.presence_threshold) continue;
        Hand2d hand;
        hand.detector_box = palm.detector_box;
        hand.detector_score = palm.score;
        hand.presence = presence;
        hand.right_hand_score = probability(output[handedness_index][0]);
        for (std::size_t point = 0; point < hand.points.size(); ++point) {
            float x = output[0][point * 3U];
            float y = output[0][point * 3U + 1U];
            if (landmark.is_onnx() || std::max(std::abs(x), std::abs(y)) <= 2.0F) {
                x *= static_cast<float>(model_size);
                y *= static_cast<float>(model_size);
            }
            hand.points[point] = {
                static_cast<float>(crop_to_source(0, 0) * x + crop_to_source(0, 1) * y +
                                   crop_to_source(0, 2)),
                static_cast<float>(crop_to_source(1, 0) * x + crop_to_source(1, 1) * y +
                                   crop_to_source(1, 2))};
            if (!landmark.is_onnx() && output.size() >= 4U && output[3].size() == 63U) {
                hand.world_points[point] = {output[3][point * 3U], output[3][point * 3U + 1U],
                                            output[3][point * 3U + 2U]};
                hand.world_points_metric = true;
            }
        }
        hands.push_back(hand);
    }
    return hands;
}

std::vector<PalmRegion> tracked_regions(const std::vector<Hand2d>& hands,
                                        int image_width, int image_height) {
    std::vector<PalmRegion> regions;
    regions.reserve(hands.size());
    const cv::Rect2f image_bounds{0.0F, 0.0F, static_cast<float>(image_width),
                                  static_cast<float>(image_height)};
    for (const Hand2d& hand : hands) {
        float minimum_x = std::numeric_limits<float>::max();
        float minimum_y = std::numeric_limits<float>::max();
        float maximum_x = std::numeric_limits<float>::lowest();
        float maximum_y = std::numeric_limits<float>::lowest();
        for (const cv::Point2f& point : hand.points) {
            minimum_x = std::min(minimum_x, point.x);
            minimum_y = std::min(minimum_y, point.y);
            maximum_x = std::max(maximum_x, point.x);
            maximum_y = std::max(maximum_y, point.y);
        }
        cv::Rect2f hand_box{minimum_x, minimum_y, maximum_x - minimum_x,
                            maximum_y - minimum_y};
        hand_box &= image_bounds;
        if (hand_box.width < 4.0F || hand_box.height < 4.0F) continue;
        const float side = std::max(hand_box.width, hand_box.height) * 1.45F;
        const cv::Point2f direction = hand.points[9] - hand.points[0];
        float rotation = static_cast<float>(
            std::atan2(direction.y, direction.x) * 180.0 / CV_PI + 90.0);
        while (rotation > 180.0F) rotation -= 360.0F;
        while (rotation < -180.0F) rotation += 360.0F;
        regions.push_back(PalmRegion{hand.detector_score,
                                     (minimum_x + maximum_x) * 0.5F,
                                     (minimum_y + maximum_y) * 0.5F,
                                     side, hand_box, rotation});
    }
    return regions;
}

bool plausible_model_shape(const std::array<cv::Vec3f, 21>& points, double& span) {
    for (const cv::Vec3f& point : points) {
        if (!std::isfinite(point[0]) || !std::isfinite(point[1]) ||
            !std::isfinite(point[2])) {
            return false;
        }
    }
    span = cv::norm(points[12] - points[0]);
    // The model is expected to be in metres. Keep this deliberately broad;
    // the stronger, camera-space gate below handles stereo-specific failures.
    if (span < 0.03 || span > 0.50) return false;
    double maximum_radius = 0.0;
    for (const cv::Vec3f& point : points) {
        maximum_radius = std::max(maximum_radius, cv::norm(point - points[0]));
    }
    if (maximum_radius > span * 2.25) return false;
    const double palm_width = cv::norm(points[5] - points[17]);
    if (palm_width < span * 0.10 || palm_width > span * 1.60) return false;
    constexpr std::array<std::pair<std::size_t, std::size_t>, 20> bones{{
        {0U, 1U}, {1U, 2U}, {2U, 3U}, {3U, 4U}, {0U, 5U}, {5U, 6U}, {6U, 7U},
        {7U, 8U}, {5U, 9U}, {9U, 10U}, {10U, 11U}, {11U, 12U}, {9U, 13U},
        {13U, 14U}, {14U, 15U}, {15U, 16U}, {13U, 17U}, {17U, 18U},
        {18U, 19U}, {19U, 20U}}};
    for (const auto [first, second] : bones) {
        const double length = cv::norm(points[first] - points[second]);
        if (length < span * 0.002 || length > span * 0.95) return false;
    }
    return true;
}

bool plausible_camera_shape(const StereoHand& hand) {
    if (hand.valid_count != 21U) return false;
    const cv::Vec3d wrist = hand.points[0];
    const double span = cv::norm(hand.points[12] - wrist);
    if (span < 0.08 || span > 0.32) return false;
    double maximum_radius = 0.0;
    for (const cv::Vec3d& point : hand.points) {
        if (!std::isfinite(point[0]) || !std::isfinite(point[1]) ||
            !std::isfinite(point[2])) return false;
        maximum_radius = std::max(maximum_radius, cv::norm(point - wrist));
    }
    if (maximum_radius > 0.48) return false;
    const double palm_width = cv::norm(hand.points[5] - hand.points[17]);
    return palm_width >= 0.015 && palm_width <= 0.24;
}

StereoHand triangulate(const Hand2d& left, const Hand2d& right,
                       const fay_capture::StereoRectifier& rectifier,
                       cv::Size processing_size,
                       std::size_t left_index, std::size_t right_index) {
    std::vector<cv::Point2f> left_pixels(left.points.begin(), left.points.end());
    std::vector<cv::Point2f> right_pixels(right.points.begin(), right.points.end());
    const auto& calibration = rectifier.calibration();
    std::array<cv::Matx33d, 2> camera = calibration.camera_matrix;
    const double scale_x = static_cast<double>(processing_size.width) /
                           calibration.calibration_size.width;
    const double scale_y = static_cast<double>(processing_size.height) /
                           calibration.calibration_size.height;
    for (auto& matrix : camera) {
        matrix(0, 0) *= scale_x;
        matrix(0, 2) *= scale_x;
        matrix(1, 1) *= scale_y;
        matrix(1, 2) *= scale_y;
    }
    std::vector<cv::Point2f> left_normalized;
    std::vector<cv::Point2f> right_normalized;
    cv::fisheye::undistortPoints(left_pixels, left_normalized, camera[0],
                                 calibration.distortion[0]);
    cv::fisheye::undistortPoints(right_pixels, right_normalized, camera[1],
                                 calibration.distortion[1]);
    StereoHand result;
    result.left_index = left_index;
    result.right_index = right_index;
    const cv::Matx33d right_to_left = calibration.rotation_right_from_left.t();
    const cv::Vec3d right_origin_left =
        -(right_to_left * calibration.translation_right_from_left);
    double error_sum = 0.0;
    for (std::size_t index = 0; index < result.points.size(); ++index) {
        cv::Vec3d left_ray{left_normalized[index].x, left_normalized[index].y, 1.0};
        cv::Vec3d right_ray = right_to_left *
            cv::Vec3d{right_normalized[index].x, right_normalized[index].y, 1.0};
        left_ray /= cv::norm(left_ray);
        right_ray /= cv::norm(right_ray);
        const cv::Vec3d w0 = -right_origin_left;
        const double a = left_ray.dot(left_ray);
        const double b = left_ray.dot(right_ray);
        const double c = right_ray.dot(right_ray);
        const double d = left_ray.dot(w0);
        const double e = right_ray.dot(w0);
        const double denominator = a * c - b * b;
        if (std::abs(denominator) < 1e-8) continue;
        const double left_distance = (b * e - c * d) / denominator;
        const double right_distance = (a * e - b * d) / denominator;
        const cv::Vec3d from_left = left_ray * left_distance;
        const cv::Vec3d from_right = right_origin_left + right_ray * right_distance;
        const cv::Vec3d point = (from_left + from_right) * 0.5;
        const cv::Vec3d point_in_right =
            calibration.rotation_right_from_left * point + calibration.translation_right_from_left;
        const double ray_error = cv::norm(from_left - from_right);
        if (point[2] < 0.08 || point[2] > 4.0 || point_in_right[2] < 0.08 ||
            ray_error > 0.08) {
            continue;
        }
        result.points[index] = point;
        result.valid[index] = true;
        ++result.valid_count;
        error_sum += ray_error;
    }
    result.stereo_valid_count = result.valid_count;
    result.mean_ray_error_m = result.stereo_valid_count == 0U
                                  ? std::numeric_limits<double>::infinity()
                                  : error_sum / static_cast<double>(result.stereo_valid_count);

    // RKNN's legacy model contains metric-ish local world landmarks.  ONNX's
    // third coordinate is only relative depth, so it is intentionally excluded
    // from PnP and the result remains direct fisheye stereo.
    const cv::Vec3f model_wrist = left.world_points[0];
    double raw_model_span = 0.0;
    const bool model_shape_valid = left.world_points_metric &&
                                   plausible_model_shape(left.world_points, raw_model_span);
    result.model_span_m = raw_model_span;
    if (model_shape_valid && result.stereo_valid_count >= 5U) {
        const double model_scale = 0.18 / raw_model_span;
        std::vector<cv::Point3f> object_points;
        object_points.reserve(21U);
        for (const cv::Vec3f& point : left.world_points) {
            const cv::Vec3f relative = point - model_wrist;
            object_points.emplace_back(static_cast<float>(relative[0] * model_scale),
                                       static_cast<float>(relative[1] * model_scale),
                                       static_cast<float>(relative[2] * model_scale));
        }
        cv::Vec3d rotation_vector{};
        cv::Vec3d translation_vector{};
        if (cv::solvePnP(object_points, left_normalized, cv::Matx33d::eye(), cv::noArray(),
                         rotation_vector, translation_vector, false, cv::SOLVEPNP_ITERATIVE) &&
            translation_vector[2] > 0.05) {
            cv::Matx33d model_rotation;
            cv::Rodrigues(rotation_vector, model_rotation);
            std::array<cv::Vec3d, 21> model_points{};
            for (std::size_t index = 0; index < model_points.size(); ++index) {
                const cv::Point3f& point = object_points[index];
                const cv::Vec3d rectified_point =
                    model_rotation * cv::Vec3d{point.x, point.y, point.z} +
                    translation_vector;
                model_points[index] = rectified_point;
            }
            std::array<std::vector<double>, 3> translation_samples;
            constexpr std::array<std::size_t, 5> palm_indices{0U, 5U, 9U, 13U, 17U};
            for (const std::size_t index : palm_indices) {
                if (!result.valid[index]) continue;
                const cv::Vec3d delta = result.points[index] - model_points[index];
                for (std::size_t axis = 0; axis < 3U; ++axis) {
                    translation_samples[axis].push_back(delta[static_cast<int>(axis)]);
                }
            }
            cv::Vec3d correction{};
            bool has_correction = true;
            for (std::size_t axis = 0; axis < 3U; ++axis) {
                auto& samples = translation_samples[axis];
                if (samples.empty()) {
                    has_correction = false;
                    break;
                }
                const auto middle = samples.begin() + static_cast<std::ptrdiff_t>(samples.size() / 2U);
                std::nth_element(samples.begin(), middle, samples.end());
                correction[static_cast<int>(axis)] = *middle;
            }
            if (has_correction) {
                std::vector<double> shape_errors;
                for (std::size_t index = 0; index < model_points.size(); ++index) {
                    model_points[index] += correction;
                    if (result.valid[index]) {
                        shape_errors.push_back(cv::norm(result.points[index] - model_points[index]));
                    }
                }
                const auto middle = shape_errors.begin() +
                    static_cast<std::ptrdiff_t>(shape_errors.size() / 2U);
                std::nth_element(shape_errors.begin(), middle, shape_errors.end());
                result.shape_error_m = *middle;
                // Prefer the coherent landmark-model shape when it agrees with the
                // stereo rays.  A failed model fit must not discard an otherwise
                // complete and geometrically sound 21-point stereo reconstruction.
                if (result.shape_error_m < 0.07) {
                    result.points = model_points;
                    result.valid.fill(true);
                    result.valid_count = result.points.size();
                    result.model_fitted = true;
                }
            }
        }
    }
    result.shape_valid = plausible_camera_shape(result) &&
                         (!left.world_points_metric || model_shape_valid);
    const double handedness_penalty =
        std::abs(left.right_hand_score - right.right_hand_score) > 0.35F ? 0.08 : 0.0;
    const double shape_cost = result.model_fitted ? result.shape_error_m : 0.05;
    result.right_hand_score =
        0.5 * (static_cast<double>(left.right_hand_score) +
               static_cast<double>(right.right_hand_score));
    result.cost = result.mean_ray_error_m + shape_cost + handedness_penalty +
                  static_cast<double>(21U - result.stereo_valid_count) * 0.003;
    return result;
}

std::vector<StereoHand> pair_hands(const std::vector<Hand2d>& left,
                                   const std::vector<Hand2d>& right,
                                   const fay_capture::StereoRectifier& rectifier,
                                   cv::Size processing_size) {
    std::vector<StereoHand> candidates;
    for (std::size_t left_index = 0; left_index < left.size(); ++left_index) {
        for (std::size_t right_index = 0; right_index < right.size(); ++right_index) {
            StereoHand candidate = triangulate(left[left_index], right[right_index], rectifier,
                                                processing_size, left_index, right_index);
            const bool coherent_model = candidate.model_fitted &&
                                        candidate.stereo_valid_count >= 15U;
            const bool complete_direct_stereo = candidate.stereo_valid_count == 21U &&
                                                candidate.mean_ray_error_m < 0.04;
            if (candidate.shape_valid && candidate.valid_count == 21U &&
                (coherent_model || complete_direct_stereo)) {
                candidates.push_back(candidate);
            }
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](const StereoHand& first,
                                                        const StereoHand& second) {
        return first.cost < second.cost;
    });
    std::array<bool, 2> used_left{};
    std::array<bool, 2> used_right{};
    std::vector<StereoHand> result;
    for (const StereoHand& candidate : candidates) {
        if (used_left[candidate.left_index] || used_right[candidate.right_index]) continue;
        used_left[candidate.left_index] = true;
        used_right[candidate.right_index] = true;
        result.push_back(candidate);
    }
    return result;
}

class HandednessStabilizer {
public:
    void update(std::vector<StereoHand>& hands, std::uint64_t sequence) {
        std::array<bool, 2> used_tracks{};
        for (StereoHand& hand : hands) {
            const cv::Vec3d wrist = hand.points[0];
            int best_track = -1;
            double best_distance = 0.30;
            for (std::size_t index = 0; index < tracks_.size(); ++index) {
                if (used_tracks[index] || !tracks_[index].active ||
                    sequence > tracks_[index].sequence + 30U) continue;
                const double distance = cv::norm(wrist - tracks_[index].wrist);
                if (distance < best_distance) {
                    best_distance = distance;
                    best_track = static_cast<int>(index);
                }
            }
            if (best_track < 0) {
                for (std::size_t index = 0; index < tracks_.size(); ++index) {
                    if (!used_tracks[index] && !tracks_[index].active) {
                        best_track = static_cast<int>(index);
                        break;
                    }
                }
            }
            if (best_track < 0) best_track = 0;
            Track& track = tracks_[static_cast<std::size_t>(best_track)];
            if (!track.active || sequence > track.sequence + 30U) {
                track.score = hand.right_hand_score;
                track.right = track.score >= 0.5;
            } else {
                track.score = 0.82 * track.score + 0.18 * hand.right_hand_score;
                // Hysteresis suppresses a single-eye/model flip without
                // preventing a deliberate hand identity change.
                if (track.right && track.score < 0.35) track.right = false;
                if (!track.right && track.score > 0.65) track.right = true;
            }
            track.active = true;
            track.wrist = wrist;
            track.sequence = sequence;
            used_tracks[static_cast<std::size_t>(best_track)] = true;
            hand.track_id = static_cast<std::uint32_t>(best_track);
            hand.right_hand_score = track.score;
            hand.right_handed = track.right;
        }
        for (std::size_t index = 0; index < tracks_.size(); ++index) {
            if (!used_tracks[index] && tracks_[index].active &&
                sequence > tracks_[index].sequence + 30U) {
                tracks_[index].active = false;
            }
        }
    }

private:
    struct Track {
        bool active = false;
        bool right = false;
        double score = 0.5;
        cv::Vec3d wrist{};
        std::uint64_t sequence = 0U;
    };
    std::array<Track, 2> tracks_{};
};

void append_image_hands(std::ostringstream& out, const std::vector<Hand2d>& hands,
                        const std::vector<StereoHand>& stereo, bool left_eye,
                        double display_scale) {
    out << '[';
    for (std::size_t hand_index = 0; hand_index < hands.size(); ++hand_index) {
        if (hand_index != 0U) out << ',';
        const Hand2d& hand = hands[hand_index];
        const StereoHand* matched = nullptr;
        for (const StereoHand& candidate : stereo) {
            if ((left_eye && candidate.left_index == hand_index) ||
                (!left_eye && candidate.right_index == hand_index)) {
                matched = &candidate;
                break;
            }
        }
        const double right_hand_score = matched == nullptr
            ? static_cast<double>(hand.right_hand_score)
            : matched->right_hand_score;
        out << "{\"id\":" << hand_index << ",\"handedness\":\""
            << (right_hand_score >= 0.5 ? "right" : "left")
            << "\",\"right_hand_score\":" << right_hand_score
            << ",\"confidence\":" << std::min(hand.detector_score, hand.presence)
            << ",\"box\":[" << hand.detector_box.x * display_scale << ','
            << hand.detector_box.y * display_scale << ','
            << hand.detector_box.width * display_scale << ','
            << hand.detector_box.height * display_scale
            << "],\"landmarks\":[";
        for (std::size_t point = 0; point < hand.points.size(); ++point) {
            if (point != 0U) out << ',';
            out << '[' << hand.points[point].x * display_scale << ','
                << hand.points[point].y * display_scale << ']';
        }
        out << "]}";
    }
    out << ']';
}

std::string make_json(const fay_capture::PreviewFrame& frame,
                      const std::vector<Hand2d>& left, const std::vector<Hand2d>& right,
                       const std::vector<StereoHand>& stereo,
                       const HandPerformance& performance,
                       std::uint64_t frames_skipped, double display_scale,
                       const std::string& inference_backend) {
    std::ostringstream out;
    out << std::setprecision(9) << "{\"schema_version\":3,\"coordinate_frame\":\"camera0\""
        << ",\"image_space\":\"source_fisheye\",\"inference_backend\":\""
        << inference_backend << "\",\"units\":\"metres\",\"frame_sequence\":" << frame.metadata.stream_sequence
        << ",\"sdk_sequence\":" << frame.metadata.sdk_sequence
        << ",\"image_width\":" << frame.metadata.width
        << ",\"eye_height\":" << frame.metadata.height / 2U
        << ",\"processing_width\":" << frame.metadata.width / 2U
        << ",\"processing_eye_height\":" << frame.metadata.height / 4U
        << ",\"image_timestamp_ns\":" << frame.metadata.sensor_timestamp_ns
        << ",\"processed_monotonic_ns\":" << fay_capture::monotonic_now_ns()
        << ",\"processing_ms\":" << performance.processing_ms
        << ",\"rectification_ms\":" << performance.rectification_ms
        << ",\"detector_ms\":" << performance.detector_ms
        << ",\"landmark_ms\":" << performance.landmark_ms
        << ",\"geometry_ms\":" << performance.geometry_ms
        << ",\"rate_hz\":" << performance.rate_hz
        << ",\"detector_ran\":" << (performance.detector_ran ? "true" : "false")
        << ",\"detector_candidates_left\":" << performance.detector_candidates_left
        << ",\"detector_candidates_right\":" << performance.detector_candidates_right
        << ",\"landmark_inferences\":" << performance.landmark_inferences
        << ",\"frames_skipped\":" << frames_skipped
        << ",\"detections_left\":" << left.size()
        << ",\"detections_right\":" << right.size()
        << ",\"image_hands\":{\"left\":";
    append_image_hands(out, left, stereo, true, display_scale);
    out << ",\"right\":";
    append_image_hands(out, right, stereo, false, display_scale);
    out << "},\"hands\":[";
    for (std::size_t hand_index = 0; hand_index < stereo.size(); ++hand_index) {
        if (hand_index != 0U) out << ',';
        const StereoHand& hand = stereo[hand_index];
        const Hand2d& left_hand = left[hand.left_index];
        out << "{\"id\":" << hand_index << ",\"model_handedness\":\""
            << (hand.right_handed ? "right" : "left")
            << "\",\"right_hand_score\":" << hand.right_hand_score
            << ",\"confidence\":" << std::min(left_hand.detector_score, left_hand.presence)
            << ",\"valid_points\":" << hand.valid_count
            << ",\"stereo_valid_points\":" << hand.stereo_valid_count
            << ",\"mean_ray_error_m\":" << hand.mean_ray_error_m
            << ",\"shape_error_m\":";
        if (std::isfinite(hand.shape_error_m)) out << hand.shape_error_m;
        else out << "null";
        out << ",\"shape_valid\":" << (hand.shape_valid ? "true" : "false")
            << ",\"track_id\":" << hand.track_id
            << ",\"handedness\":\"" << (hand.right_handed ? "right" : "left")
            << "\",\"geometry_source\":\""
            << (hand.model_fitted ? "stereo_anchored_model" : "direct_stereo") << '"'
            << ",\"model_span_raw\":" << hand.model_span_m << ",\"landmarks\":[";
        for (std::size_t point = 0; point < hand.points.size(); ++point) {
            if (point != 0U) out << ',';
            if (!hand.valid[point]) {
                out << "null";
            } else {
                out << '[' << hand.points[point][0] << ',' << hand.points[point][1] << ','
                    << hand.points[point][2] << ']';
            }
        }
        out << "]}";
    }
    out << "]}";
    return out.str();
}

void write_atomic(const std::filesystem::path& path, const std::string& payload) {
    if (path.empty()) return;
    const std::filesystem::path temporary = path.string() + ".tmp";
    std::ofstream out(temporary, std::ios::out | std::ios::trunc);
    if (!out.is_open()) return;
    out << payload << '\n';
    out.close();
    std::error_code error;
    std::filesystem::rename(temporary, path, error);
    if (error) {
        std::filesystem::remove(path, error);
        error.clear();
        std::filesystem::rename(temporary, path, error);
    }
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options options = parse_options(argc, argv);
        std::signal(SIGINT, signal_handler);
        std::signal(SIGTERM, signal_handler);
        fay_capture::PreviewReader reader(options.shm_name);
        std::string error;
        if (!reader.open(error)) throw std::runtime_error(error + "; start fay_capture first");
        fay_capture::StereoRectifier rectifier;
        if (!rectifier.load(options.calibration_path, error)) {
            throw std::runtime_error(error);
        }
        std::array<fay_capture::HandModel, 2> detectors;
        std::array<fay_capture::HandModel, 2> landmarks;
        if (!detectors[0].open(options.detector_path, 0, error) ||
            !detectors[1].open(options.detector_path, 1, error) ||
            !landmarks[0].open(options.landmark_path, 1, error) ||
            !landmarks[1].open(options.landmark_path, 2, error)) {
            throw std::runtime_error(error);
        }
        if (detectors[0].is_onnx() != landmarks[0].is_onnx() ||
            detectors[0].is_onnx() != detectors[1].is_onnx() ||
            landmarks[0].is_onnx() != landmarks[1].is_onnx()) {
            throw std::runtime_error("detector and landmark models must use the same backend");
        }
        const bool onnx_backend = detectors[0].is_onnx();
        if ((!onnx_backend &&
             (detectors[0].input_width() != 192U || detectors[0].input_height() != 192U ||
              landmarks[0].input_width() != 224U || landmarks[0].input_height() != 224U)) ||
            (onnx_backend &&
             (detectors[0].input_width() != 256U || detectors[0].input_height() != 256U ||
              landmarks[0].input_width() != 256U || landmarks[0].input_height() != 256U))) {
            throw std::runtime_error("unexpected hand model input dimensions");
        }
        std::ofstream recording;
        if (!options.output_path.empty()) {
            std::filesystem::create_directories(options.output_path.parent_path());
            recording.open(options.output_path, std::ios::out | std::ios::app);
            if (!recording.is_open()) throw std::runtime_error("cannot open hand JSONL output");
        }
        PalmDecoder decoder;
        if (onnx_backend) {
            if (options.anchors_path.empty() ||
                !decoder.load_onnx_anchors(options.anchors_path, error)) {
                throw std::runtime_error(error.empty() ? "--anchors is required for ONNX" : error);
            }
        }
        const std::string inference_backend = detectors[0].backend_name();
        std::cerr << "Hand inference backend: " << inference_backend << '\n';
        fay_capture::PreviewFrame frame;
        std::uint64_t last_sequence = std::numeric_limits<std::uint64_t>::max();
        std::uint64_t processed = 0;
        std::uint64_t skipped = 0;
        double average_ms = 0.0;
        double rate_hz = 0.0;
        std::array<std::vector<PalmRegion>, 2> tracking_regions;
        HandednessStabilizer handedness_stabilizer;
        std::uint32_t tracked_frames_since_detector = options.detector_interval;
        std::chrono::steady_clock::time_point last_completed;
        const auto interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / options.maximum_fps));
        auto next_frame_time = std::chrono::steady_clock::now();
        while (!g_stop.load(std::memory_order_relaxed)) {
            if (!reader.read_latest(frame) || frame.metadata.stream_sequence == last_sequence) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now < next_frame_time) {
                std::this_thread::sleep_until(next_frame_time);
            }
            next_frame_time = std::chrono::steady_clock::now() + interval;
            if (last_sequence != std::numeric_limits<std::uint64_t>::max() &&
                frame.metadata.stream_sequence > last_sequence + 1U) {
                skipped += frame.metadata.stream_sequence - last_sequence - 1U;
            }
            last_sequence = frame.metadata.stream_sequence;
            if (frame.metadata.height < 2U || frame.metadata.height % 2U != 0U ||
                (frame.metadata.channels != 1U && frame.metadata.channels != 3U)) {
                continue;
            }
            const auto started = std::chrono::steady_clock::now();
            const int type = frame.metadata.channels == 1U ? CV_8UC1 : CV_8UC3;
            cv::Mat stacked(static_cast<int>(frame.metadata.height),
                            static_cast<int>(frame.metadata.width), type,
                            frame.pixels.data(), frame.metadata.step);
            const int eye_height = stacked.rows / 2;
            cv::Mat eyes[2] = {stacked.rowRange(0, eye_height),
                               stacked.rowRange(eye_height, eye_height * 2)};
            cv::Mat bgr[2];
            for (int eye = 0; eye < 2; ++eye) {
                if (frame.metadata.channels == 1U) {
                    cv::cvtColor(eyes[eye], bgr[eye], cv::COLOR_GRAY2BGR);
                } else if (frame.metadata.encoding == AIE_RGB8) {
                    cv::cvtColor(eyes[eye], bgr[eye], cv::COLOR_RGB2BGR);
                } else {
                    bgr[eye] = eyes[eye];
                }
            }
            const int source_eye_width = bgr[0].cols;
            const int source_eye_height = bgr[0].rows;
            const cv::Size processing_size{
                std::max(1, source_eye_width / 2),
                std::max(1, source_eye_height / 2)};
            cv::Mat processing_bgr[2];
            for (int eye = 0; eye < 2; ++eye) {
                cv::resize(bgr[eye], processing_bgr[eye], processing_size, 0.0, 0.0,
                           cv::INTER_AREA);
                bgr[eye] = processing_bgr[eye];
            }
            const double display_scale =
                static_cast<double>(source_eye_width) / processing_size.width;
            HandPerformance performance;
            // Detection and 2D landmarks stay in the source fisheye image.
            // Only the rays are undistorted during stereo triangulation.
            performance.rectification_ms = 0.0;
            std::array<std::vector<PalmRegion>, 2> palms;
            const bool have_stereo_tracks = !tracking_regions[0].empty() &&
                                            !tracking_regions[1].empty();
            performance.detector_ran = !have_stereo_tracks ||
                                       tracked_frames_since_detector >= options.detector_interval;
            if (performance.detector_ran) {
                std::array<std::string, 2> detector_errors;
                const auto detector_started = std::chrono::steady_clock::now();
                auto right_detector = std::async(std::launch::async, [&] {
                    return detect_palms(bgr[1], detectors[1], decoder, options,
                                        detector_errors[1]);
                });
                palms[0] = detect_palms(bgr[0], detectors[0], decoder, options,
                                        detector_errors[0]);
                palms[1] = right_detector.get();
                performance.detector_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - detector_started).count();
                if (!detector_errors[0].empty()) throw std::runtime_error(detector_errors[0]);
                if (!detector_errors[1].empty()) throw std::runtime_error(detector_errors[1]);
                performance.detector_candidates_left = palms[0].size();
                performance.detector_candidates_right = palms[1].size();
                tracked_frames_since_detector = 0U;
            } else {
                palms = tracking_regions;
                ++tracked_frames_since_detector;
            }
            performance.landmark_inferences = palms[0].size() + palms[1].size();

            std::array<std::vector<Hand2d>, 2> image_hands;
            std::array<std::string, 2> landmark_errors;
            const auto landmark_started = std::chrono::steady_clock::now();
            std::future<std::vector<Hand2d>> right_landmarks;
            if (!palms[1].empty()) {
                right_landmarks = std::async(std::launch::async, [&] {
                    return run_landmarks(bgr[1], palms[1], landmarks[1], options,
                                         landmark_errors[1]);
                });
            }
            if (!palms[0].empty()) {
                image_hands[0] = run_landmarks(bgr[0], palms[0], landmarks[0], options,
                                               landmark_errors[0]);
            }
            if (right_landmarks.valid()) image_hands[1] = right_landmarks.get();
            performance.landmark_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - landmark_started).count();
            if (!landmark_errors[0].empty()) throw std::runtime_error(landmark_errors[0]);
            if (!landmark_errors[1].empty()) throw std::runtime_error(landmark_errors[1]);
            for (std::size_t eye = 0; eye < tracking_regions.size(); ++eye) {
                tracking_regions[eye] = tracked_regions(image_hands[eye], bgr[eye].cols,
                                                        bgr[eye].rows);
            }

            const auto geometry_started = std::chrono::steady_clock::now();
            std::vector<StereoHand> stereo =
                pair_hands(image_hands[0], image_hands[1], rectifier, processing_size);
            handedness_stabilizer.update(stereo, frame.metadata.stream_sequence);
            performance.geometry_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - geometry_started).count();
            const auto completed = std::chrono::steady_clock::now();
            performance.processing_ms = std::chrono::duration<double, std::milli>(
                completed - started).count();
            if (last_completed.time_since_epoch().count() != 0) {
                const double seconds = std::chrono::duration<double>(completed - last_completed).count();
                if (seconds > 0.0) {
                    const double instantaneous_rate = 1.0 / seconds;
                    rate_hz = rate_hz == 0.0 ? instantaneous_rate
                                             : 0.9 * rate_hz + 0.1 * instantaneous_rate;
                }
            }
            last_completed = completed;
            performance.rate_hz = rate_hz;
            average_ms = processed == 0U ? performance.processing_ms
                                         : 0.95 * average_ms + 0.05 * performance.processing_ms;
            ++processed;
            const std::string payload = make_json(frame, image_hands[0], image_hands[1],
                                                  stereo, performance, skipped, display_scale,
                                                  inference_backend);
            write_atomic(options.status_path, payload);
            if (recording.is_open()) {
                recording << payload << '\n';
                if (processed % 15U == 0U) recording.flush();
            }
            if (processed % 15U == 0U) {
                std::cerr << "Hand: frames=" << processed << " skipped=" << skipped
                          << " candidates=" << palms[0].size() << '/' << palms[1].size()
                          << " detections=" << image_hands[0].size() << '/'
                          << image_hands[1].size()
                          << " source=" << (performance.detector_ran ? "detect" : "track")
                          << " stereo=" << stereo.size() << " processing=" << std::fixed
                          << std::setprecision(1) << performance.processing_ms
                          << " ms rectify=" << performance.rectification_ms
                          << " ms detector=" << performance.detector_ms
                          << " ms landmark=" << performance.landmark_ms
                          << " ms geometry=" << performance.geometry_ms
                          << " ms rate=" << performance.rate_hz
                          << " Hz avg=" << average_ms << " ms\n";
            }
        }
        if (recording.is_open()) recording.flush();
        std::cerr << "Hand tracker stopped: frames=" << processed << " skipped=" << skipped << '\n';
        return EXIT_SUCCESS;
    } catch (const std::exception& exception) {
        std::cerr << "Error: " << exception.what() << '\n';
        return EXIT_FAILURE;
    }
}
