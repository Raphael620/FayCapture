#include "fay_capture/mpp_encoder.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <thread>
#include <utility>

namespace fay_capture {
namespace {

std::string shell_quote(const std::string& text) {
    std::string quoted{"'"};
    for (const char character : text) {
        if (character == '\'') quoted += "'\"'\"'";
        else quoted += character;
    }
    quoted += '\'';
    return quoted;
}

bool command_succeeds(const char* command) {
    return std::system(command) == 0;
}

H265Backend resolve_backend(H265Backend requested) {
    if (requested != H265Backend::Auto) return requested;
#if defined(__aarch64__) || defined(__arm64__)
    if (command_succeeds(
            "command -v gst-launch-1.0 >/dev/null 2>&1 && "
            "gst-inspect-1.0 mpph265enc >/dev/null 2>&1")) {
        return H265Backend::RockchipMpp;
    }
#endif
    return H265Backend::Ffmpeg;
}

}  // namespace

MppEncoder::MppEncoder(MppEncoderOptions options)
    : options_(std::move(options)), free_slots_(options_.frame_slots),
      ready_slots_(options_.frame_slots) {}

MppEncoder::~MppEncoder() {
    stop();
}

bool MppEncoder::start(std::string& error) {
    if (options_.frame_slots < 2U || options_.max_frame_bytes == 0U ||
        options_.frame_rate <= 0.0 || options_.fixed_qp > 51U) {
        error = "invalid MPP encoder options";
        return false;
    }
    try {
        frames_.reserve(options_.frame_slots);
        for (std::size_t index = 0; index < options_.frame_slots; ++index) {
            frames_.emplace_back(options_.max_frame_bytes);
            if (!free_slots_.push(static_cast<std::uint32_t>(index))) {
                error = "failed to initialize MPP queue";
                return false;
            }
        }
    } catch (const std::exception& exception) {
        error = exception.what();
        return false;
    }
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&MppEncoder::run, this);
    return true;
}

void MppEncoder::stop() {
    running_.store(false, std::memory_order_release);
    if (worker_.joinable()) worker_.join();
}

bool MppEncoder::try_enqueue(const FrameSlot& source) noexcept {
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
        (void)free_slots_.push(index);
        frames_dropped_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }
    frames_enqueued_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

bool MppEncoder::open_output(const FrameMetadata& metadata, std::string& error) {
    if (metadata.width == 0U || metadata.height == 0U || metadata.channels != 3U ||
        metadata.step != metadata.width * 3U ||
        metadata.data_bytes != metadata.step * metadata.height) {
        error = "H.265 mode requires tightly packed BGR/RGB8 input";
        return false;
    }
    const H265Backend backend = resolve_backend(options_.backend);
    const char* gst_format = metadata.encoding == AIE_RGB8 ? "rgb" : "bgr";
    const char* ffmpeg_format = metadata.encoding == AIE_RGB8 ? "rgb24" : "bgr24";
    const auto rounded_fps = static_cast<unsigned>(std::lround(options_.frame_rate));
    std::ostringstream command;
    if (backend == H265Backend::RockchipMpp) {
        command << "gst-launch-1.0 -q fdsrc fd=0 blocksize=" << metadata.data_bytes
                << " ! videoparse format=" << gst_format << " width=" << metadata.width
                << " height=" << metadata.height << " framerate=" << rounded_fps << "/1"
                << " ! queue max-size-buffers=4 max-size-bytes=0 max-size-time=0"
                << " ! mpph265enc rc-mode=fixqp qp-init=" << options_.fixed_qp
                << " qp-min=" << options_.fixed_qp << " qp-max=" << options_.fixed_qp
                << " gop=" << rounded_fps << " max-pending=4 header-mode=each-idr"
                << " ! h265parse ! matroskamux ! filesink location="
                << shell_quote(options_.output_path.string());
    } else {
        command << "ffmpeg -hide_banner -loglevel error -y -f rawvideo -pixel_format "
                << ffmpeg_format << " -video_size " << metadata.width << 'x' << metadata.height
                << " -framerate " << options_.frame_rate
                << " -i pipe:0 -an -c:v libx265 -preset ultrafast -crf "
                << options_.fixed_qp << " -g " << rounded_fps
                << " -pix_fmt yuv420p -f matroska "
                << shell_quote(options_.output_path.string());
    }
    FILE* output = ::popen(command.str().c_str(), "w");
    if (output == nullptr) {
        error = backend == H265Backend::RockchipMpp
                    ? "cannot start GStreamer MPP H.265 encoder"
                    : "cannot start FFmpeg/libx265 encoder";
        return false;
    }
    auto index = std::make_unique<std::ofstream>(options_.index_path,
                                                  std::ios::out | std::ios::trunc);
    if (!index->is_open()) {
        (void)::pclose(output);
        error = "cannot open MPP video index";
        return false;
    }
    *index << "video_frame_index,stream_sequence,sdk_sequence,sensor_timestamp_ns,"
              "host_monotonic_ns,width,height,channels,encoding,step,data_bytes\n";
    pipe_ = output;
    index_ = std::move(index);
    return true;
}

void MppEncoder::run() {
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
        const std::size_t written = std::fwrite(slot.data.get(), 1U,
                                                slot.metadata.data_bytes, output);
        if (written != slot.metadata.data_bytes || std::ferror(output) != 0) {
            fail("GStreamer MPP input pipe failed");
        } else {
            *index_ << video_frame_index_ << ',' << slot.metadata.stream_sequence << ','
                    << slot.metadata.sdk_sequence << ',' << slot.metadata.sensor_timestamp_ns << ','
                    << slot.metadata.host_monotonic_ns << ',' << slot.metadata.width << ','
                    << slot.metadata.height << ',' << slot.metadata.channels << ','
                    << slot.metadata.encoding << ',' << slot.metadata.step << ','
                    << slot.metadata.data_bytes << '\n';
            if (!*index_) fail("write MPP video index failed");
            else {
                ++video_frame_index_;
                frames_encoded_.fetch_add(1U, std::memory_order_relaxed);
            }
        }
        (void)free_slots_.push(slot_index);
    }
    if (pipe_ != nullptr) {
        if (::pclose(static_cast<FILE*>(pipe_)) != 0) fail("H.265 encoder exited with error");
        pipe_ = nullptr;
    }
    if (index_ != nullptr) {
        index_->flush();
        index_.reset();
    }
}

void MppEncoder::fail(const std::string& message) noexcept {
    healthy_.store(false, std::memory_order_release);
    std::fprintf(stderr, "H.265 encoder error: %s\n", message.c_str());
}

MppEncoderStats MppEncoder::stats() const noexcept {
    return {frames_enqueued_.load(std::memory_order_relaxed),
            frames_encoded_.load(std::memory_order_relaxed),
            frames_dropped_.load(std::memory_order_relaxed),
            healthy_.load(std::memory_order_relaxed)};
}

}  // namespace fay_capture
