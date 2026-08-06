#pragma once

#include <array>
#include <filesystem>
#include <string>

#include <opencv2/core.hpp>

namespace fay_capture {

// Factory calibration convention:
//   p_right = R_right_from_left * p_left + t_right_from_left
//   p_left  = R_left_from_imu * p_imu + t_left_from_imu
// The latter is the convention emitted by FAYS_VIK_DumpCalib and kept in the
// normalized YAML used by the runtime.
struct StereoCalibrationData {
    std::array<cv::Matx33d, 2> camera_matrix{};
    std::array<cv::Vec4d, 2> distortion{};
    cv::Matx33d rotation_right_from_left = cv::Matx33d::eye();
    cv::Vec3d translation_right_from_left{};
    cv::Matx33d rotation_left_from_imu = cv::Matx33d::eye();
    cv::Vec3d translation_left_from_imu{};
    bool has_imu_extrinsics = false;
    cv::Size calibration_size{};
};

class StereoRectifier {
public:
    StereoRectifier() = default;

    [[nodiscard]] bool load(const std::filesystem::path& path, std::string& error);
    [[nodiscard]] bool prepare(cv::Size image_size, std::string& error);

    [[nodiscard]] bool ready() const noexcept { return ready_; }
    [[nodiscard]] bool loaded() const noexcept { return loaded_; }
    [[nodiscard]] const StereoCalibrationData& calibration() const noexcept {
        return calibration_;
    }
    [[nodiscard]] cv::Size image_size() const noexcept { return image_size_; }
    [[nodiscard]] const cv::Matx33d& left_rectified_camera_matrix() const noexcept {
        return left_rectified_camera_matrix_;
    }
    [[nodiscard]] const cv::Matx33d& right_rectified_camera_matrix() const noexcept {
        return right_rectified_camera_matrix_;
    }
    [[nodiscard]] const cv::Matx33d& left_rectification_rotation() const noexcept {
        return left_rectification_rotation_;
    }
    [[nodiscard]] const cv::Matx33d& right_rectification_rotation() const noexcept {
        return right_rectification_rotation_;
    }
    [[nodiscard]] const cv::Matx34d& left_projection_matrix() const noexcept {
        return left_projection_matrix_;
    }
    [[nodiscard]] const cv::Matx34d& right_projection_matrix() const noexcept {
        return right_projection_matrix_;
    }

    // Inputs and outputs are one eye each. The caller owns the output Mats;
    // remap reuses the precomputed maps and does not retain source storage.
    [[nodiscard]] bool rectify(const cv::Mat& left, const cv::Mat& right,
                               cv::Mat& rectified_left, cv::Mat& rectified_right,
                               std::string& error) const;

    // Origins/orientations expressed in the original left-camera coordinate
    // frame. These are useful for the UI and for converting rectified 3D data.
    [[nodiscard]] cv::Vec3d right_origin_in_left() const noexcept;
    [[nodiscard]] cv::Vec3d imu_origin_in_left() const noexcept {
        return calibration_.translation_left_from_imu;
    }

private:
    StereoCalibrationData calibration_;
    cv::Size image_size_{};
    cv::Mat left_map_x_;
    cv::Mat left_map_y_;
    cv::Mat right_map_x_;
    cv::Mat right_map_y_;
    cv::Matx33d left_rectification_rotation_ = cv::Matx33d::eye();
    cv::Matx33d right_rectification_rotation_ = cv::Matx33d::eye();
    cv::Matx33d left_rectified_camera_matrix_ = cv::Matx33d::eye();
    cv::Matx33d right_rectified_camera_matrix_ = cv::Matx33d::eye();
    cv::Matx34d left_projection_matrix_{};
    cv::Matx34d right_projection_matrix_{};
    bool loaded_ = false;
    bool ready_ = false;
};

}  // namespace fay_capture
