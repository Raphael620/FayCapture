#include "fay_capture/stereo_rectifier.hpp"

#include <cstring>
#include <stdexcept>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace fay_capture {
namespace {

cv::Matx33d read_matrix3(const cv::FileStorage& storage, const char* name) {
    cv::Mat matrix;
    storage[name] >> matrix;
    if (matrix.rows != 3 || matrix.cols != 3) {
        throw std::runtime_error(std::string("invalid calibration matrix: ") + name);
    }
    cv::Mat converted;
    matrix.convertTo(converted, CV_64F);
    cv::Matx33d result{};
    std::memcpy(result.val, converted.ptr<double>(), 9U * sizeof(double));
    return result;
}

cv::Vec4d read_vector4(const cv::FileStorage& storage, const char* name) {
    cv::Mat matrix;
    storage[name] >> matrix;
    if (matrix.total() != 4U) {
        throw std::runtime_error(std::string("invalid calibration vector: ") + name);
    }
    cv::Mat converted;
    matrix.reshape(1, 1).convertTo(converted, CV_64F);
    return {converted.at<double>(0, 0), converted.at<double>(0, 1),
            converted.at<double>(0, 2), converted.at<double>(0, 3)};
}

cv::Vec3d read_vector3(const cv::FileStorage& storage, const char* name) {
    cv::Mat matrix;
    storage[name] >> matrix;
    if (matrix.total() != 3U) {
        throw std::runtime_error(std::string("invalid calibration vector: ") + name);
    }
    cv::Mat converted;
    matrix.reshape(1, 1).convertTo(converted, CV_64F);
    return {converted.at<double>(0, 0), converted.at<double>(0, 1),
            converted.at<double>(0, 2)};
}

cv::Matx34d matrix34(const cv::Mat& matrix, const char* name) {
    if (matrix.rows != 3 || matrix.cols != 4) {
        throw std::runtime_error(std::string("invalid projection matrix: ") + name);
    }
    cv::Mat converted;
    matrix.convertTo(converted, CV_64F);
    cv::Matx34d result{};
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 4; ++column) {
            result(row, column) = converted.at<double>(row, column);
        }
    }
    return result;
}

cv::Mat mat_from_matx(const cv::Matx33d& value) {
    return cv::Mat(3, 3, CV_64F, const_cast<double*>(value.val)).clone();
}

cv::Mat mat_from_vec(const cv::Vec4d& value) {
    return cv::Mat(1, 4, CV_64F, const_cast<double*>(value.val)).clone();
}

}  // namespace

bool StereoRectifier::load(const std::filesystem::path& path, std::string& error) {
    try {
        cv::FileStorage storage(path.string(), cv::FileStorage::READ);
        if (!storage.isOpened()) {
            error = "cannot open stereo calibration: " + path.string();
            return false;
        }
        StereoCalibrationData calibration;
        calibration.calibration_size = {
            static_cast<int>(storage["image_width"]),
            static_cast<int>(storage["image_height"])};
        if (calibration.calibration_size.width <= 0 ||
            calibration.calibration_size.height <= 0) {
            throw std::runtime_error("invalid calibration dimensions");
        }
        calibration.camera_matrix[0] = read_matrix3(storage, "camera_matrix_left");
        calibration.camera_matrix[1] = read_matrix3(storage, "camera_matrix_right");
        calibration.distortion[0] = read_vector4(storage, "distortion_coefficients_left");
        calibration.distortion[1] = read_vector4(storage, "distortion_coefficients_right");
        calibration.rotation_right_from_left = read_matrix3(storage, "R");
        calibration.translation_right_from_left = read_vector3(storage, "T");

        const cv::FileNode imu_node = storage["T_imu_cam0"];
        if (!imu_node.empty()) {
            cv::Mat imu_transform;
            imu_node >> imu_transform;
            if (imu_transform.rows != 4 || imu_transform.cols != 4) {
                throw std::runtime_error("invalid T_imu_cam0 transform");
            }
            cv::Mat converted;
            imu_transform.convertTo(converted, CV_64F);
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    calibration.rotation_left_from_imu(row, column) =
                        converted.at<double>(row, column);
                }
            }
            calibration.translation_left_from_imu = {
                converted.at<double>(0, 3), converted.at<double>(1, 3),
                converted.at<double>(2, 3)};
            calibration.has_imu_extrinsics = true;
        }
        calibration_ = calibration;
        loaded_ = true;
        ready_ = false;
        left_map_x_.release();
        left_map_y_.release();
        right_map_x_.release();
        right_map_y_.release();
        return true;
    } catch (const std::exception& exception) {
        error = exception.what();
        loaded_ = false;
        ready_ = false;
        return false;
    }
}

bool StereoRectifier::prepare(cv::Size image_size, std::string& error) {
    if (!loaded_) {
        error = "stereo calibration has not been loaded";
        return false;
    }
    if (image_size.width <= 0 || image_size.height <= 0) {
        error = "invalid stereo image size";
        return false;
    }
    if (ready_ && image_size_ == image_size) return true;
    try {
        const double scale_x = static_cast<double>(image_size.width) /
                               calibration_.calibration_size.width;
        const double scale_y = static_cast<double>(image_size.height) /
                               calibration_.calibration_size.height;
        std::array<cv::Matx33d, 2> scaled_camera = calibration_.camera_matrix;
        for (auto& matrix : scaled_camera) {
            matrix(0, 0) *= scale_x;
            matrix(0, 2) *= scale_x;
            matrix(1, 1) *= scale_y;
            matrix(1, 2) *= scale_y;
        }
        const cv::Mat K_left = mat_from_matx(scaled_camera[0]);
        const cv::Mat K_right = mat_from_matx(scaled_camera[1]);
        const cv::Mat D_left = mat_from_vec(calibration_.distortion[0]);
        const cv::Mat D_right = mat_from_vec(calibration_.distortion[1]);
        const cv::Mat R = mat_from_matx(calibration_.rotation_right_from_left);
        const cv::Mat T = cv::Mat(3, 1, CV_64F,
                                  const_cast<double*>(calibration_.translation_right_from_left.val))
                              .clone();
        cv::Mat R_left, R_right, P_left, P_right, Q;
        cv::fisheye::stereoRectify(K_left, D_left, K_right, D_right, image_size, R, T,
                                    R_left, R_right, P_left, P_right, Q,
                                    cv::CALIB_ZERO_DISPARITY, cv::Size(), 0.0, 1.0);
        left_rectification_rotation_ = cv::Matx33d(R_left);
        right_rectification_rotation_ = cv::Matx33d(R_right);
        left_projection_matrix_ = matrix34(P_left, "P_left");
        right_projection_matrix_ = matrix34(P_right, "P_right");
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                left_rectified_camera_matrix_(row, column) =
                    left_projection_matrix_(row, column);
                right_rectified_camera_matrix_(row, column) =
                    right_projection_matrix_(row, column);
            }
        }
        cv::fisheye::initUndistortRectifyMap(
            K_left, D_left, R_left, P_left, image_size, CV_32FC1,
            left_map_x_, left_map_y_);
        cv::fisheye::initUndistortRectifyMap(
            K_right, D_right, R_right, P_right, image_size, CV_32FC1,
            right_map_x_, right_map_y_);
        image_size_ = image_size;
        ready_ = true;
        return true;
    } catch (const cv::Exception& exception) {
        error = exception.what();
        ready_ = false;
        return false;
    }
}

bool StereoRectifier::rectify(const cv::Mat& left, const cv::Mat& right,
                              cv::Mat& rectified_left, cv::Mat& rectified_right,
                              std::string& error) const {
    if (!ready_) {
        error = "stereo rectifier is not prepared";
        return false;
    }
    if (left.size() != image_size_ || right.size() != image_size_ ||
        left.type() != right.type()) {
        error = "stereo image size/type does not match rectifier maps";
        return false;
    }
    cv::remap(left, rectified_left, left_map_x_, left_map_y_, cv::INTER_LINEAR,
              cv::BORDER_CONSTANT);
    cv::remap(right, rectified_right, right_map_x_, right_map_y_, cv::INTER_LINEAR,
              cv::BORDER_CONSTANT);
    return true;
}

cv::Vec3d StereoRectifier::right_origin_in_left() const noexcept {
    return -(calibration_.rotation_right_from_left.t() *
             calibration_.translation_right_from_left);
}

}  // namespace fay_capture
