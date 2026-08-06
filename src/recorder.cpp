#include "fay_capture/recorder.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <ctime>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <system_error>
#include <unistd.h>

namespace fay_capture {
namespace {

std::uint64_t unix_now_ns() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count());
}

std::string session_name() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t time = std::chrono::system_clock::to_time_t(now);
    std::tm local{};
    localtime_r(&time, &local);
    const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  now.time_since_epoch()) %
                              1000;
    std::ostringstream out;
    out << std::put_time(&local, "%Y%m%d_%H%M%S") << '_' << std::setfill('0')
        << std::setw(3) << milliseconds.count();
    return out.str();
}

bool write_all(int fd, const void* data, std::size_t bytes) {
    const auto* current = static_cast<const std::uint8_t*>(data);
    while (bytes > 0U) {
        const ssize_t written = ::write(fd, current, bytes);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (written == 0) {
            return false;
        }
        const auto count = static_cast<std::size_t>(written);
        current += count;
        bytes -= count;
    }
    return true;
}

std::string json_escape(const std::string& input) {
    std::ostringstream out;
    for (const char ch : input) {
        switch (ch) {
            case '\\': out << "\\\\"; break;
            case '"': out << "\\\""; break;
            case '\n': out << "\\n"; break;
            case '\r': out << "\\r"; break;
            case '\t': out << "\\t"; break;
            default: out << ch; break;
        }
    }
    return out.str();
}

const char* capture_mode_name(CaptureMode mode) {
    switch (mode) {
        case CaptureMode::Preview: return "preview";
        case CaptureMode::Raw: return "raw";
        case CaptureMode::Ffv1: return "ffv1";
        case CaptureMode::Mpp: return "h265";
    }
    return "unknown";
}

const char* h265_backend_name(H265Backend backend) {
    switch (backend) {
        case H265Backend::Auto: return "auto";
        case H265Backend::RockchipMpp: return "mpp";
        case H265Backend::Ffmpeg: return "ffmpeg";
    }
    return "unknown";
}

}  // namespace

Recorder::Recorder(CapturePipeline& pipeline, RecorderOptions options)
    : pipeline_(pipeline), options_(std::move(options)) {}

Recorder::~Recorder() {
    stop();
}

bool Recorder::start(const std::filesystem::path& config_path, const std::string& sdk_version,
                     std::string& error) {
    if (running_.load(std::memory_order_acquire)) {
        error = "recorder is already running";
        return false;
    }
    config_path_ = config_path;
    sdk_version_ = sdk_version;
    healthy_.store(true, std::memory_order_release);
    if (!options_.preview_shm_name.empty()) {
        preview_publisher_ = std::make_unique<PreviewPublisher>(
            options_.preview_shm_name, options_.preview_max_frame_bytes);
        std::string preview_error;
        if (!preview_publisher_->open(preview_error)) {
            std::cerr << "Preview disabled: " << preview_error << '\n';
            preview_publisher_.reset();
        }
    }
    if (!options_.vio_shm_name.empty()) {
        vio_input_publisher_ = std::make_unique<VioInputPublisher>(
            options_.vio_shm_name, options_.vio_frame_slots, options_.vio_imu_slots,
            options_.vio_image_width, options_.vio_eye_height);
        std::string vio_error;
        if (!vio_input_publisher_->open(vio_error)) {
            error = "cannot start VIO input transport: " + vio_error;
            vio_input_publisher_.reset();
            close_outputs();
            preview_publisher_.reset();
            return false;
        }
    }
    running_.store(true, std::memory_order_release);
    writer_thread_ = std::thread(&Recorder::run, this);
    if (options_.mode != CaptureMode::Preview &&
        !start_recording(config_path, sdk_version, options_.mode, error)) {
        stop();
        return false;
    }
    return true;
}

bool Recorder::start_recording(const std::filesystem::path& config_path,
                               const std::string& sdk_version, CaptureMode mode,
                               std::string& error) {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (!running_.load(std::memory_order_acquire)) {
        error = "recorder is not running";
        return false;
    }
    if (recording_.load(std::memory_order_acquire)) {
        error = "recorder is already recording";
        return false;
    }
    if (mode == CaptureMode::Preview) {
        error = "recording mode must be raw, ffv1, or h265";
        return false;
    }
    config_path_ = config_path;
    sdk_version_ = sdk_version;
    recording_mode_ = mode;
    ffv1_encoder_.reset();
    mpp_encoder_.reset();
    imu_sync_points_.clear();
    pending_frame_sync_.reset();
    previous_frame_timestamp_ns_ = 0U;
    last_image_timestamp_ns_ = 0U;
    last_imu_timestamp_ns_ = 0U;
    nominal_image_interval_ns_ = 0U;
    previous_sdk_sequence_ = 0;
    has_previous_sdk_sequence_ = false;
    last_preview_publish_ns_ = 0U;
    images_written_.store(0U, std::memory_order_relaxed);
    image_bytes_written_.store(0U, std::memory_order_relaxed);
    imu_written_.store(0U, std::memory_order_relaxed);
    image_timestamp_regressions_.store(0U, std::memory_order_relaxed);
    imu_timestamp_regressions_.store(0U, std::memory_order_relaxed);
    image_sdk_sequence_gaps_.store(0U, std::memory_order_relaxed);
    image_timestamp_gap_events_.store(0U, std::memory_order_relaxed);
    estimated_sensor_frames_missing_.store(0U, std::memory_order_relaxed);
    if (!open_outputs(config_path, sdk_version, mode, error)) {
        close_outputs();
        return false;
    }
    recording_.store(true, std::memory_order_release);
    return true;
}

void Recorder::stop_recording() {
    std::lock_guard<std::mutex> lock(output_mutex_);
    if (!recording_.exchange(false, std::memory_order_acq_rel)) {
        return;
    }
    finalize_pending_sync();
    (void)sync_data_files();
    if (ffv1_encoder_ != nullptr) {
        ffv1_encoder_->stop();
    }
    if (mpp_encoder_ != nullptr) {
        mpp_encoder_->stop();
    }
    write_manifest(config_path_, sdk_version_, true);
    close_outputs();
    ffv1_encoder_.reset();
    mpp_encoder_.reset();
}

void Recorder::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel) && !writer_thread_.joinable()) {
        return;
    }
    pipeline_.wake_writer();
    if (writer_thread_.joinable()) {
        writer_thread_.join();
    }
    stop_recording();
    preview_publisher_.reset();
    vio_input_publisher_.reset();
}

bool Recorder::open_outputs(const std::filesystem::path& config_path,
                            const std::string& sdk_version, CaptureMode mode,
                            std::string& error) {
    std::error_code ec;
    std::filesystem::create_directories(options_.output_root, ec);
    if (ec) {
        error = "cannot create output root: " + ec.message();
        return false;
    }

    session_directory_ = options_.output_root / session_name();
    std::filesystem::create_directory(session_directory_, ec);
    if (ec) {
        error = "cannot create session directory: " + ec.message();
        return false;
    }

    imu_fd_ = ::open((session_directory_ / "imu.bin").c_str(),
                     O_CREAT | O_TRUNC | O_WRONLY | O_CLOEXEC, 0644);
    imu_csv_.open(session_directory_ / "imu.csv", std::ios::out | std::ios::trunc);
    if (mode == CaptureMode::Raw) {
        stereo_fd_ = ::open((session_directory_ / "stereo.bin").c_str(),
                            O_CREAT | O_TRUNC | O_WRONLY | O_CLOEXEC, 0644);
    }
    if ((mode == CaptureMode::Raw && stereo_fd_ < 0) || imu_fd_ < 0 || !imu_csv_.is_open()) {
        error = "cannot open recording output files: " + std::string(std::strerror(errno));
        return false;
    }

    if (mode == CaptureMode::Raw) {
        frames_csv_.open(session_directory_ / "frames.csv", std::ios::out | std::ios::trunc);
    }
    sync_csv_.open(session_directory_ / "sync.csv", std::ios::out | std::ios::trunc);
    if ((mode == CaptureMode::Raw && !frames_csv_.is_open()) || !sync_csv_.is_open()) {
        error = "cannot open CSV index files";
        return false;
    }
    if (frames_csv_.is_open()) {
        frames_csv_ << "stream_sequence,sdk_sequence,sensor_timestamp_ns,host_monotonic_ns,"
                       "file_offset,width,height,channels,encoding,step,data_bytes\n";
    }
    imu_csv_ << "stream_sequence,sensor_timestamp_ns,host_monotonic_ns,gx,gy,gz,ax,ay,az\n";
    if (!imu_csv_) {
        error = "cannot write imu.csv header";
        return false;
    }
    sync_csv_ << "stream_sequence,sdk_sequence,image_timestamp_ns,previous_image_timestamp_ns,"
                 "imu_first_sequence,imu_last_sequence,imu_count,nearest_imu_sequence,"
                 "nearest_delta_ns\n";

    StreamFileHeader stereo_header{};
    stereo_header.created_unix_ns = unix_now_ns();
    StreamFileHeader imu_header{};
    std::memcpy(imu_header.magic, "FAYIMU01", 8U);
    imu_header.version = kFormatVersion;
    imu_header.header_bytes = sizeof(StreamFileHeader);
    imu_header.created_unix_ns = stereo_header.created_unix_ns;
    if (stereo_fd_ >= 0) {
        std::memcpy(stereo_header.magic, "FAYSTRM1", 8U);
        stereo_header.version = kFormatVersion;
        stereo_header.header_bytes = sizeof(StreamFileHeader);
    }
    if ((stereo_fd_ >= 0 && !write_all(stereo_fd_, &stereo_header, sizeof(stereo_header))) ||
        !write_all(imu_fd_, &imu_header, sizeof(imu_header))) {
        error = "cannot write stream headers";
        return false;
    }
    stereo_offset_ = stereo_fd_ >= 0 ? sizeof(StreamFileHeader) : 0U;

    if (mode == CaptureMode::Ffv1) {
        ffv1_encoder_ = std::make_unique<Ffv1Encoder>(Ffv1EncoderOptions{
            session_directory_ / "stereo_ffv1.mkv", session_directory_ / "video_frames.csv",
            options_.video_frame_rate, 16U, options_.preview_max_frame_bytes});
        if (!ffv1_encoder_->start(error)) {
            ffv1_encoder_.reset();
            return false;
        }
    }
    if (mode == CaptureMode::Mpp) {
        mpp_encoder_ = std::make_unique<MppEncoder>(MppEncoderOptions{
            session_directory_ / "stereo_h265.mkv", session_directory_ / "video_frames.csv",
            options_.video_frame_rate, 16U, options_.preview_max_frame_bytes,
            options_.mpp_fixed_qp, options_.h265_backend});
        if (!mpp_encoder_->start(error)) {
            mpp_encoder_.reset();
            return false;
        }
    }

    const auto config_copy = session_directory_ / "capture_config.yaml";
    std::filesystem::copy_file(config_path, config_copy,
                               std::filesystem::copy_options::overwrite_existing, ec);
    if (ec) {
        error = "cannot copy capture config: " + ec.message();
        return false;
    }
    write_manifest(config_path, sdk_version, false);
    last_sync_monotonic_ns_ = monotonic_now_ns();
    return true;
}

void Recorder::close_outputs() {
    if (imu_csv_.is_open()) {
        imu_csv_.close();
    }
    if (frames_csv_.is_open()) {
        frames_csv_.close();
    }
    if (sync_csv_.is_open()) {
        sync_csv_.close();
    }
    if (stereo_fd_ >= 0) {
        ::close(stereo_fd_);
        stereo_fd_ = -1;
    }
    if (imu_fd_ >= 0) {
        ::close(imu_fd_);
        imu_fd_ = -1;
    }
}

void Recorder::run() {
    while (healthy_.load(std::memory_order_acquire) &&
           (running_.load(std::memory_order_acquire) ||
            pipeline_.stats().ready_frames > 0U ||
            pipeline_.stats().recycle_frames > 0U || pipeline_.stats().queued_imu > 0U)) {
        bool did_work = drain_imu();
        std::uint32_t slot_index = 0;
        while (pipeline_.pop_recycle_frame(slot_index)) {
            pipeline_.release_frame(slot_index);
            did_work = true;
        }
        while (pipeline_.pop_frame(slot_index)) {
            did_work = true;
            if (!write_frame(slot_index)) {
                pipeline_.release_frame(slot_index);
                running_.store(false, std::memory_order_release);
                break;
            }
            pipeline_.release_frame(slot_index);
            (void)drain_imu();
        }

        if (recording_.load(std::memory_order_acquire) &&
            options_.data_sync_interval_seconds > 0.0) {
            const std::uint64_t now = monotonic_now_ns();
            const auto interval_ns = static_cast<std::uint64_t>(
                options_.data_sync_interval_seconds * 1'000'000'000.0);
            if (now - last_sync_monotonic_ns_ >= interval_ns) {
                if (!sync_data_files()) {
                    fail("fdatasync failed");
                    running_.store(false, std::memory_order_release);
                }
                last_sync_monotonic_ns_ = now;
            }
        }

        if (!did_work) {
            pipeline_.wait_for_data(std::chrono::milliseconds(2));
        }
    }
    (void)drain_imu();
}

bool Recorder::drain_imu() {
    std::lock_guard<std::mutex> lock(output_mutex_);
    std::array<ImuRecord, 512U> records{};
    std::ostringstream csv_batch;
    csv_batch << std::setprecision(17);
    std::size_t count = 0;
    bool popped = false;
    ImuSample sample;
    while (count < records.size() && pipeline_.pop_imu(sample)) {
        popped = true;
        if (vio_input_publisher_ != nullptr) {
            vio_input_publisher_->publish_imu(sample);
        }
        if (last_imu_timestamp_ns_ != 0U && sample.sensor_timestamp_ns < last_imu_timestamp_ns_) {
            imu_timestamp_regressions_.fetch_add(1U, std::memory_order_relaxed);
        }
        last_imu_timestamp_ns_ = sample.sensor_timestamp_ns;
        if (recording_.load(std::memory_order_acquire)) {
            ImuRecord& record = records[count];
            record.magic = kImuRecordMagic;
            record.version = static_cast<std::uint16_t>(kFormatVersion);
            record.record_bytes = static_cast<std::uint16_t>(sizeof(ImuRecord));
            record.stream_sequence = sample.stream_sequence;
            record.sensor_timestamp_ns = sample.sensor_timestamp_ns;
            record.host_monotonic_ns = sample.host_monotonic_ns;
            for (std::size_t axis = 0; axis < 3U; ++axis) {
                record.gyro[axis] = sample.gyro[axis];
                record.acc[axis] = sample.acc[axis];
            }
            csv_batch << sample.stream_sequence << ',' << sample.sensor_timestamp_ns << ','
                      << sample.host_monotonic_ns << ',' << sample.gyro[0] << ','
                      << sample.gyro[1] << ',' << sample.gyro[2] << ',' << sample.acc[0] << ','
                      << sample.acc[1] << ',' << sample.acc[2] << '\n';
            imu_sync_points_.push_back(ImuSyncPoint{sample.stream_sequence,
                                                    sample.sensor_timestamp_ns});
        }
        ++count;
    }
    if (!recording_.load(std::memory_order_acquire)) {
        imu_written_.fetch_add(static_cast<std::uint64_t>(count), std::memory_order_relaxed);
        return popped;
    }
    if (count == 0U) {
        return false;
    }
    if (!write_all(imu_fd_, records.data(), count * sizeof(ImuRecord))) {
        fail("write imu.bin failed");
        return false;
    }
    imu_csv_ << csv_batch.str();
    if (!imu_csv_) {
        fail("write imu.csv failed");
        return false;
    }
    imu_written_.fetch_add(static_cast<std::uint64_t>(count), std::memory_order_relaxed);
    return true;
}

bool Recorder::write_frame(std::uint32_t slot_index) {
    (void)drain_imu();
    std::lock_guard<std::mutex> lock(output_mutex_);
    finalize_pending_sync();

    FrameSlot& slot = pipeline_.frame(slot_index);
    const FrameMetadata& meta = slot.metadata;
    if (vio_input_publisher_ != nullptr) {
        vio_input_publisher_->publish_frame(slot);
    }
    if (last_image_timestamp_ns_ != 0U) {
        if (meta.sensor_timestamp_ns < last_image_timestamp_ns_) {
            image_timestamp_regressions_.fetch_add(1U, std::memory_order_relaxed);
        } else {
            const std::uint64_t interval = meta.sensor_timestamp_ns - last_image_timestamp_ns_;
            if (interval > 0U) {
                if (nominal_image_interval_ns_ == 0U || interval < nominal_image_interval_ns_) {
                    nominal_image_interval_ns_ = interval;
                } else if (interval > nominal_image_interval_ns_ + nominal_image_interval_ns_ / 2U) {
                    image_timestamp_gap_events_.fetch_add(1U, std::memory_order_relaxed);
                    const std::uint64_t periods =
                        (interval + nominal_image_interval_ns_ / 2U) / nominal_image_interval_ns_;
                    if (periods > 1U) {
                        estimated_sensor_frames_missing_.fetch_add(periods - 1U,
                                                                   std::memory_order_relaxed);
                    }
                }
            }
        }
    }
    if (has_previous_sdk_sequence_ && meta.sdk_sequence > previous_sdk_sequence_ + 1) {
        image_sdk_sequence_gaps_.fetch_add(
            static_cast<std::uint64_t>(meta.sdk_sequence - previous_sdk_sequence_ - 1),
            std::memory_order_relaxed);
    }
    last_image_timestamp_ns_ = meta.sensor_timestamp_ns;
    previous_sdk_sequence_ = meta.sdk_sequence;
    has_previous_sdk_sequence_ = true;

    const bool recording = recording_.load(std::memory_order_acquire);
    bool recorded_frame = false;
    if (recording && recording_mode_ == CaptureMode::Raw) {
        ImageRecordHeader header{};
        header.magic = kStereoRecordMagic;
        header.version = static_cast<std::uint16_t>(kFormatVersion);
        header.header_bytes = static_cast<std::uint16_t>(sizeof(ImageRecordHeader));
        header.stream_sequence = meta.stream_sequence;
        header.sensor_timestamp_ns = meta.sensor_timestamp_ns;
        header.host_monotonic_ns = meta.host_monotonic_ns;
        header.sdk_sequence = meta.sdk_sequence;
        header.device_id = meta.device_id;
        header.width = meta.width;
        header.height = meta.height;
        header.channels = meta.channels;
        header.encoding = meta.encoding;
        header.step = meta.step;
        header.data_bytes = meta.data_bytes;

        const std::uint64_t record_offset = stereo_offset_;
        if (!write_all(stereo_fd_, &header, sizeof(header)) ||
            !write_all(stereo_fd_, slot.data.get(), meta.data_bytes)) {
            fail("write stereo.bin failed");
            return false;
        }
        stereo_offset_ += sizeof(header) + meta.data_bytes;
        frames_csv_ << meta.stream_sequence << ',' << meta.sdk_sequence << ','
                    << meta.sensor_timestamp_ns << ',' << meta.host_monotonic_ns << ','
                    << record_offset << ',' << meta.width << ',' << meta.height << ','
                    << meta.channels << ',' << meta.encoding << ',' << meta.step << ','
                    << meta.data_bytes << '\n';
        if (!frames_csv_) {
            fail("write frames.csv failed");
            return false;
        }
        image_bytes_written_.fetch_add(meta.data_bytes, std::memory_order_relaxed);
        recorded_frame = true;
    } else if (recording && recording_mode_ == CaptureMode::Ffv1) {
        recorded_frame = ffv1_encoder_ != nullptr && ffv1_encoder_->try_enqueue(slot);
    } else if (recording && recording_mode_ == CaptureMode::Mpp) {
        recorded_frame = mpp_encoder_ != nullptr && mpp_encoder_->try_enqueue(slot);
    }
    if (recorded_frame) {
        images_written_.fetch_add(1U, std::memory_order_relaxed);
    }

    if (preview_publisher_ != nullptr && options_.preview_fps > 0.0) {
        const auto minimum_interval_ns = static_cast<std::uint64_t>(
            1'000'000'000.0 / options_.preview_fps);
        if (last_preview_publish_ns_ == 0U ||
            meta.host_monotonic_ns - last_preview_publish_ns_ >= minimum_interval_ns) {
            preview_publisher_->publish(slot);
            last_preview_publish_ns_ = meta.host_monotonic_ns;
        }
    }

    if (recording && recorded_frame) {
        pending_frame_sync_ = PendingFrameSync{meta.stream_sequence, meta.sdk_sequence,
                                               meta.sensor_timestamp_ns,
                                               previous_frame_timestamp_ns_};
        previous_frame_timestamp_ns_ = meta.sensor_timestamp_ns;
    }
    return true;
}

void Recorder::finalize_pending_sync() {
    if (!pending_frame_sync_.has_value() || !sync_csv_.is_open()) {
        return;
    }
    const PendingFrameSync frame = *pending_frame_sync_;
    std::uint64_t first_sequence = 0;
    std::uint64_t last_sequence = 0;
    std::uint64_t nearest_sequence = 0;
    std::int64_t nearest_delta = 0;
    std::uint64_t count = 0;
    std::uint64_t best_abs_delta = std::numeric_limits<std::uint64_t>::max();

    while (!imu_sync_points_.empty() &&
           imu_sync_points_.front().timestamp_ns <= frame.timestamp_ns) {
        const ImuSyncPoint point = imu_sync_points_.front();
        imu_sync_points_.pop_front();
        if (point.timestamp_ns <= frame.previous_timestamp_ns) {
            continue;
        }
        if (count == 0U) {
            first_sequence = point.sequence;
        }
        last_sequence = point.sequence;
        ++count;
        const std::int64_t delta = static_cast<std::int64_t>(point.timestamp_ns) -
                                   static_cast<std::int64_t>(frame.timestamp_ns);
        const std::uint64_t abs_delta = static_cast<std::uint64_t>(std::llabs(delta));
        if (abs_delta < best_abs_delta) {
            best_abs_delta = abs_delta;
            nearest_sequence = point.sequence;
            nearest_delta = delta;
        }
    }

    sync_csv_ << frame.stream_sequence << ',' << frame.sdk_sequence << ','
              << frame.timestamp_ns << ',' << frame.previous_timestamp_ns << ','
              << first_sequence << ',' << last_sequence << ',' << count << ','
              << nearest_sequence << ',' << nearest_delta << '\n';
    if (!sync_csv_) {
        fail("write sync.csv failed");
    }
    pending_frame_sync_.reset();
}

bool Recorder::sync_data_files() {
    if (imu_csv_.is_open()) {
        imu_csv_.flush();
    }
    if (frames_csv_.is_open()) {
        frames_csv_.flush();
    }
    if (sync_csv_.is_open()) {
        sync_csv_.flush();
    }
    const bool streams_ok = stereo_fd_ < 0 || ::fdatasync(stereo_fd_) == 0;
    const bool imu_ok = imu_fd_ < 0 || ::fdatasync(imu_fd_) == 0;
    return streams_ok && imu_ok && (!imu_csv_.is_open() || static_cast<bool>(imu_csv_)) &&
           (!frames_csv_.is_open() || static_cast<bool>(frames_csv_)) &&
           (!sync_csv_.is_open() || static_cast<bool>(sync_csv_));
}

void Recorder::write_manifest(const std::filesystem::path& config_path,
                              const std::string& sdk_version, bool final) {
    if (session_directory_.empty()) {
        return;
    }
    const auto pipeline_stats = pipeline_.stats();
    const auto recorder_stats = stats_unlocked();
    std::ofstream out(session_directory_ / "session.json", std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        return;
    }
    out << "{\n"
        << "  \"format_version\": " << kFormatVersion << ",\n"
        << "  \"state\": \"" << (final ? "complete" : "recording") << "\",\n"
        << "  \"sdk_version\": \"" << json_escape(sdk_version) << "\",\n"
        << "  \"capture_mode\": \"" << capture_mode_name(recording_mode_) << "\",\n"
        << "  \"imu_csv_file\": \"imu.csv\",\n"
        << "  \"imu_binary_file\": \"imu.bin\",\n"
        << "  \"video_file\": \""
        << (recording_mode_ == CaptureMode::Mpp ? "stereo_h265.mkv" :
            recording_mode_ == CaptureMode::Ffv1 ? "stereo_ffv1.mkv" :
            recording_mode_ == CaptureMode::Raw ? "stereo.bin" : "") << "\",\n"
        << "  \"video_frame_rate\": " << options_.video_frame_rate << ",\n"
        << "  \"h265_backend\": \"" << h265_backend_name(options_.h265_backend) << "\",\n"
        << "  \"h265_quality\": " << options_.mpp_fixed_qp << ",\n"
        << "  \"source_config\": \"" << json_escape(config_path.string()) << "\",\n"
        << "  \"images_received\": " << pipeline_stats.images_received << ",\n"
        << "  \"images_written\": " << recorder_stats.images_written << ",\n"
        << "  \"images_dropped_no_slot\": "
        << pipeline_stats.images_dropped_no_slot << ",\n"
        << "  \"images_dropped_invalid\": "
        << pipeline_stats.images_dropped_invalid << ",\n"
        << "  \"images_dropped_oversize\": "
        << pipeline_stats.images_dropped_oversize << ",\n"
        << "  \"imu_received\": " << pipeline_stats.imu_received << ",\n"
        << "  \"imu_written\": " << recorder_stats.imu_written << ",\n"
        << "  \"imu_dropped_queue_full\": "
        << pipeline_stats.imu_dropped_queue_full << ",\n"
        << "  \"image_timestamp_regressions\": "
        << recorder_stats.image_timestamp_regressions << ",\n"
        << "  \"imu_timestamp_regressions\": "
        << recorder_stats.imu_timestamp_regressions << ",\n"
        << "  \"image_sdk_sequence_gaps\": "
        << recorder_stats.image_sdk_sequence_gaps << ",\n"
        << "  \"image_timestamp_gap_events\": "
        << recorder_stats.image_timestamp_gap_events << ",\n"
        << "  \"estimated_sensor_frames_missing\": "
        << recorder_stats.estimated_sensor_frames_missing << ",\n"
        << "  \"video_frames_encoded\": " << recorder_stats.video_frames_encoded << ",\n"
        << "  \"video_frames_dropped\": " << recorder_stats.video_frames_dropped << ",\n"
        << "  \"healthy\": " << (recorder_stats.healthy ? "true" : "false") << "\n"
        << "}\n";
}

void Recorder::fail(const std::string& message) {
    healthy_.store(false, std::memory_order_release);
    std::cerr << "Recorder error: " << message << " (" << std::strerror(errno) << ")\n";
}

RecorderStatsSnapshot Recorder::stats_unlocked() const noexcept {
    const bool ffv1_healthy = ffv1_encoder_ == nullptr || ffv1_encoder_->stats().healthy;
    const bool mpp_healthy = mpp_encoder_ == nullptr || mpp_encoder_->stats().healthy;
    const std::uint64_t encoded =
        (ffv1_encoder_ == nullptr ? 0U : ffv1_encoder_->stats().frames_encoded) +
        (mpp_encoder_ == nullptr ? 0U : mpp_encoder_->stats().frames_encoded);
    const std::uint64_t dropped =
        (ffv1_encoder_ == nullptr ? 0U : ffv1_encoder_->stats().frames_dropped) +
        (mpp_encoder_ == nullptr ? 0U : mpp_encoder_->stats().frames_dropped);
    return RecorderStatsSnapshot{
        images_written_.load(std::memory_order_relaxed),
        image_bytes_written_.load(std::memory_order_relaxed),
        imu_written_.load(std::memory_order_relaxed),
        image_timestamp_regressions_.load(std::memory_order_relaxed),
        imu_timestamp_regressions_.load(std::memory_order_relaxed),
        image_sdk_sequence_gaps_.load(std::memory_order_relaxed),
        image_timestamp_gap_events_.load(std::memory_order_relaxed),
        estimated_sensor_frames_missing_.load(std::memory_order_relaxed),
        encoded,
        dropped,
        healthy_.load(std::memory_order_relaxed) && ffv1_healthy && mpp_healthy};
}

RecorderStatsSnapshot Recorder::stats() const noexcept {
    std::lock_guard<std::mutex> lock(output_mutex_);
    return stats_unlocked();
}

}  // namespace fay_capture
