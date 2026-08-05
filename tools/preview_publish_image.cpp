#include <chrono>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "fay_capture/preview_shm.hpp"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " LEFT_IMAGE RIGHT_IMAGE [SHM_NAME]\n";
        return 2;
    }
    const std::string shm_name = argc > 3 ? argv[3] : "/fay_capture_preview_test";
    cv::Mat left = cv::imread(argv[1], cv::IMREAD_COLOR);
    cv::Mat right = cv::imread(argv[2], cv::IMREAD_COLOR);
    if (left.empty() || right.empty() || left.size() != right.size()) {
        std::cerr << "Cannot read equal-size stereo images\n";
        return 1;
    }
    cv::Mat stacked;
    cv::vconcat(left, right, stacked);
    const std::size_t bytes = stacked.total() * stacked.elemSize();
    fay_capture::FrameSlot slot(bytes);
    slot.metadata.stream_sequence = 1;
    slot.metadata.sensor_timestamp_ns = 1;
    slot.metadata.host_monotonic_ns = fay_capture::monotonic_now_ns();
    slot.metadata.width = static_cast<std::uint32_t>(stacked.cols);
    slot.metadata.height = static_cast<std::uint32_t>(stacked.rows);
    slot.metadata.channels = 3;
    slot.metadata.encoding = AIE_BGR8;
    slot.metadata.step = static_cast<std::uint32_t>(stacked.step);
    slot.metadata.data_bytes = static_cast<std::uint32_t>(bytes);
    std::memcpy(slot.data.get(), stacked.data, bytes);
    fay_capture::PreviewPublisher publisher(shm_name, bytes);
    std::string error;
    if (!publisher.open(error)) {
        std::cerr << error << '\n';
        return 1;
    }
    publisher.publish(slot);
    std::cout << "Published one stereo frame to " << shm_name << " for 5 seconds\n";
    std::this_thread::sleep_for(std::chrono::seconds(5));
    return 0;
}
