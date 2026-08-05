#include "fay_capture/preview_shm.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <new>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>

namespace fay_capture {
namespace {

void close_mapping(int& fd, void*& mapping, std::size_t& bytes) noexcept {
    if (mapping != nullptr) {
        (void)::munmap(mapping, bytes);
        mapping = nullptr;
    }
    if (fd >= 0) {
        (void)::close(fd);
        fd = -1;
    }
    bytes = 0;
}

bool valid_shm_name(const std::string& name) {
    return name.size() > 1U && name.front() == '/';
}

}  // namespace

PreviewPublisher::PreviewPublisher(std::string shm_name, std::size_t capacity_bytes)
    : shm_name_(std::move(shm_name)), capacity_bytes_(capacity_bytes) {}

PreviewPublisher::~PreviewPublisher() {
    close_mapping(fd_, mapping_, mapping_bytes_);
}

bool PreviewPublisher::open(std::string& error) {
    if (!valid_shm_name(shm_name_)) {
        error = "shared-memory name must start with '/': " + shm_name_;
        return false;
    }
    mapping_bytes_ = sizeof(PreviewShmHeader) + capacity_bytes_;
    fd_ = ::shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0660);
    if (fd_ < 0) {
        error = "shm_open failed: " + std::string(std::strerror(errno));
        return false;
    }
    if (::ftruncate(fd_, static_cast<off_t>(mapping_bytes_)) != 0) {
        error = "ftruncate failed: " + std::string(std::strerror(errno));
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    mapping_ = ::mmap(nullptr, mapping_bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (mapping_ == MAP_FAILED) {
        mapping_ = nullptr;
        error = "mmap failed: " + std::string(std::strerror(errno));
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    header_ = new (mapping_) PreviewShmHeader{};
    header_->header_bytes = static_cast<std::uint16_t>(sizeof(PreviewShmHeader));
    header_->capacity_bytes = static_cast<std::uint32_t>(capacity_bytes_);
    pixels_ = reinterpret_cast<std::uint8_t*>(mapping_) + sizeof(PreviewShmHeader);
    return true;
}

void PreviewPublisher::publish(const FrameSlot& slot) noexcept {
    if (header_ == nullptr || slot.metadata.data_bytes > capacity_bytes_) {
        return;
    }
    std::uint64_t generation = header_->generation.load(std::memory_order_relaxed);
    if ((generation & 1U) != 0U) {
        ++generation;
    }
    header_->generation.store(generation + 1U, std::memory_order_release);

    const FrameMetadata& meta = slot.metadata;
    header_->data_bytes = meta.data_bytes;
    header_->stream_sequence = meta.stream_sequence;
    header_->sensor_timestamp_ns = meta.sensor_timestamp_ns;
    header_->host_monotonic_ns = meta.host_monotonic_ns;
    header_->sdk_sequence = meta.sdk_sequence;
    header_->device_id = meta.device_id;
    header_->width = meta.width;
    header_->height = meta.height;
    header_->channels = meta.channels;
    header_->encoding = meta.encoding;
    header_->step = meta.step;
    header_->published_monotonic_ns = monotonic_now_ns();
    std::memcpy(pixels_, slot.data.get(), meta.data_bytes);

    std::atomic_thread_fence(std::memory_order_release);
    header_->generation.store(generation + 2U, std::memory_order_release);
}

PreviewReader::PreviewReader(std::string shm_name) : shm_name_(std::move(shm_name)) {}

PreviewReader::~PreviewReader() {
    close_mapping(fd_, mapping_, mapping_bytes_);
}

bool PreviewReader::open(std::string& error) {
    if (!valid_shm_name(shm_name_)) {
        error = "shared-memory name must start with '/': " + shm_name_;
        return false;
    }
    fd_ = ::shm_open(shm_name_.c_str(), O_RDONLY, 0);
    if (fd_ < 0) {
        error = "shm_open failed: " + std::string(std::strerror(errno));
        return false;
    }
    struct stat info {};
    if (::fstat(fd_, &info) != 0 || info.st_size < static_cast<off_t>(sizeof(PreviewShmHeader))) {
        error = "shared-memory object is too small";
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    mapping_bytes_ = static_cast<std::size_t>(info.st_size);
    mapping_ = ::mmap(nullptr, mapping_bytes_, PROT_READ, MAP_SHARED, fd_, 0);
    if (mapping_ == MAP_FAILED) {
        mapping_ = nullptr;
        error = "mmap failed: " + std::string(std::strerror(errno));
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    header_ = static_cast<const PreviewShmHeader*>(mapping_);
    if (header_->magic != kPreviewShmMagic || header_->version != kPreviewShmVersion ||
        header_->header_bytes != sizeof(PreviewShmHeader) ||
        sizeof(PreviewShmHeader) + header_->capacity_bytes > mapping_bytes_) {
        error = "shared-memory object has an incompatible header";
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    pixels_ = reinterpret_cast<const std::uint8_t*>(mapping_) + sizeof(PreviewShmHeader);
    return true;
}

bool PreviewReader::read_latest(PreviewFrame& frame) noexcept {
    if (header_ == nullptr) {
        return false;
    }
    for (int attempt = 0; attempt < 3; ++attempt) {
        const std::uint64_t before = header_->generation.load(std::memory_order_acquire);
        if ((before & 1U) != 0U || before == 0U) {
            continue;
        }
        const std::uint32_t data_bytes = header_->data_bytes;
        if (data_bytes == 0U || data_bytes > header_->capacity_bytes) {
            return false;
        }
        FrameMetadata meta{};
        meta.stream_sequence = header_->stream_sequence;
        meta.sensor_timestamp_ns = header_->sensor_timestamp_ns;
        meta.host_monotonic_ns = header_->host_monotonic_ns;
        meta.sdk_sequence = header_->sdk_sequence;
        meta.device_id = header_->device_id;
        meta.width = header_->width;
        meta.height = header_->height;
        meta.channels = header_->channels;
        meta.encoding = header_->encoding;
        meta.step = header_->step;
        meta.data_bytes = data_bytes;
        const std::uint64_t published_monotonic_ns = header_->published_monotonic_ns;
        frame.pixels.resize(data_bytes);
        std::memcpy(frame.pixels.data(), pixels_, data_bytes);
        std::atomic_thread_fence(std::memory_order_acquire);
        const std::uint64_t after = header_->generation.load(std::memory_order_acquire);
        if (before == after && (after & 1U) == 0U) {
            frame.metadata = meta;
            frame.published_monotonic_ns = published_monotonic_ns;
            return true;
        }
    }
    return false;
}

}  // namespace fay_capture
