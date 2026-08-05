#include "fay_capture/ffv1_encoder.hpp"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <thread>
#include <utility>

namespace fay_capture {
namespace {

std::string shell_quote(const std::string& text) {
    std::string quoted{"'"};
    for (const char character : text) {
        if (character == '\'') {
            quoted += "'\\\"'\\\"'";
        } else {
            quoted += character;
        }
    }
    quoted += '\'';
    return quoted;
}

}  // namespace

Ffv1Encoder::Ffv1Encoder(Ffv1EncoderOptions options)
    : options_(std::move(options)), free_slots_(options_.frame_slots),
      ready_slots_(options_.frame_slots) {}

Ffv1Encoder::~Ffv1Encoder() {
    stop();
}

bool Ffv1Encoder::start(std::string& error) {
    if (options_.frame_slots < 2U || options_.max_frame_bytes == 0U ||
        options_.frame_rate <= 0.0) {
        error = "invalid FFV1 encoder options";
        return false;
    }
    try {
        frames_.reserve(options_.frame_slots);
        for (std::size_t index = 0; index < options_.frame_slots; ++index) {
            frames_.emplace_back(options_.max_frame_bytes);
            if (!free_slots_.push(static_cast<std::uint32_t>(index))) {
                error = "failed to initialize FFV1 queue";
                return false;
            }
        }
    } catch (const std::exception& exception) {
        error = exception.what();
        return false;
    }
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&Ffv1Encoder::run, this);
    return true;
}

void Ffv1Encoder::stop() {
    running_.store(false, std::memory_order_release);
    if (worker_.joinable()) {
        worker_.join();
    }
}

bool Ffv1Encoder::try_enqueue(const FrameSlot& source) noexcept {
    if (!healthy_.load(std::memory_order_acquire) ||
        source.metadata.data_bytes > options_.max_frame_bytes) {
        frames_dropped_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }
    std::uint32_t index = 0;
    if (!free_slots_.pop(index)) {
        frames_dropped_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }
    FrameSlot& destination = frames_[index];
    destination.metadata = source.metadata;
    std::memcpy(destination.data.get(), source.data.get(), source.metadata.data_bytes);
    if (!ready_slots_.push(index)) {
        frames_dropped_.fetch_add(1U, std::memory_order_relaxed);
        (void)free_slots_.push(index);
        return false;
    }
    frames_enqueued_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

bool Ffv1Encoder::open_output(const FrameMetadata& metadata, std::string& error) {
    if (metadata.width == 0U || metadata.height == 0U ||
        (metadata.channels != 1U && metadata.channels != 3U) || metadata.step == 0U) {
        error = "unsupported FFV1 input image format";
        return false;
    }
    const std::string pixel_format = metadata.channels == 1U ? "gray" : "bgr24";
    std::ostringstream command;
    command << "ffmpeg -hide_banner -loglevel error -y -f rawvideo -pixel_format "
            << pixel_format << " -video_size " << metadata.width << 'x' << metadata.height
            << " -framerate " << options_.frame_rate
            << " -i pipe:0 -an -c:v ffv1 -level 3 -g 1 -threads 4 -f matroska "
            << shell_quote(options_.output_path.string());
    FILE* output = ::popen(command.str().c_str(), "w");
    if (output == nullptr) {
        error = "cannot start ffmpeg";
        return false;
    }
    auto index = std::make_unique<std::ofstream>(options_.index_path,
                                                  std::ios::out | std::ios::trunc);
    if (!index->is_open()) {
        (void)::pclose(output);
        error = "cannot open video frame index";
        return false;
    }
    *index << "video_frame_index,stream_sequence,sdk_sequence,sensor_timestamp_ns,"
              "host_monotonic_ns,width,height,channels,encoding,step,data_bytes\n";
    pipe_ = output;
    index_ = std::move(index);
    return true;
}

void Ffv1Encoder::run() {
    while (running_.load(std::memory_order_acquire) || ready_slots_.size_approx() > 0U) {
        std::uint32_t slot_index = 0;
        if (!ready_slots_.pop(slot_index)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        FrameSlot& slot = frames_[slot_index];
        if (pipe_ == nullptr) {
            std::string error;
            if (!open_output(slot.metadata, error)) {
                fail(error);
                (void)free_slots_.push(slot_index);
                continue;
            }
        }
        FILE* output = static_cast<FILE*>(pipe_);
        const std::size_t written = std::fwrite(slot.data.get(), 1U, slot.metadata.data_bytes, output);
        if (written != slot.metadata.data_bytes || std::ferror(output) != 0) {
            fail("ffmpeg input pipe failed");
        } else {
            *index_ << video_frame_index_ << ',' << slot.metadata.stream_sequence << ','
                    << slot.metadata.sdk_sequence << ',' << slot.metadata.sensor_timestamp_ns << ','
                    << slot.metadata.host_monotonic_ns << ',' << slot.metadata.width << ','
                    << slot.metadata.height << ',' << slot.metadata.channels << ','
                    << slot.metadata.encoding << ',' << slot.metadata.step << ','
                    << slot.metadata.data_bytes << '\n';
            if (!*index_) {
                fail("write video frame index failed");
            } else {
                ++video_frame_index_;
                frames_encoded_.fetch_add(1U, std::memory_order_relaxed);
            }
        }
        (void)free_slots_.push(slot_index);
    }
    if (pipe_ != nullptr) {
        FILE* output = static_cast<FILE*>(pipe_);
        if (::pclose(output) != 0) {
            fail("ffmpeg exited with an error");
        }
        pipe_ = nullptr;
    }
    if (index_ != nullptr) {
        index_->flush();
        index_.reset();
    }
}

void Ffv1Encoder::fail(const std::string& message) noexcept {
    healthy_.store(false, std::memory_order_release);
    std::fprintf(stderr, "FFV1 encoder error: %s\n", message.c_str());
}

Ffv1EncoderStats Ffv1Encoder::stats() const noexcept {
    return Ffv1EncoderStats{frames_enqueued_.load(std::memory_order_relaxed),
                            frames_encoded_.load(std::memory_order_relaxed),
                            frames_dropped_.load(std::memory_order_relaxed),
                            healthy_.load(std::memory_order_relaxed)};
}

}  // namespace fay_capture
