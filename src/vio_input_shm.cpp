#include "fay_capture/vio_input_shm.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <new>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace fay_capture {
namespace {

constexpr std::size_t kCacheLineBytes = 64U;

std::size_t align_up(std::size_t value) noexcept {
    return (value + kCacheLineBytes - 1U) & ~(kCacheLineBytes - 1U);
}

bool valid_shm_name(const std::string& name) {
    return name.size() > 1U && name.front() == '/';
}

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

}  // namespace

VioInputPublisher::VioInputPublisher(std::string shm_name, std::uint32_t frame_slots,
                                     std::uint32_t imu_slots, std::uint32_t image_width,
                                     std::uint32_t eye_height)
    : shm_name_(std::move(shm_name)), frame_slots_(frame_slots), imu_slots_(imu_slots),
      image_width_(image_width), eye_height_(eye_height),
      frame_capacity_bytes_(image_width * eye_height * 2U),
      frame_slot_bytes_(static_cast<std::uint32_t>(
          align_up(sizeof(VioFrameSlotHeader) + frame_capacity_bytes_))),
      imu_slot_bytes_(static_cast<std::uint32_t>(align_up(sizeof(VioImuSlot)))) {}

VioInputPublisher::~VioInputPublisher() {
    close_mapping(fd_, mapping_, mapping_bytes_);
}

bool VioInputPublisher::open(std::string& error) {
    if (!valid_shm_name(shm_name_) || frame_slots_ < 2U || imu_slots_ < 2U ||
        image_width_ == 0U || eye_height_ == 0U) {
        error = "invalid VIO shared-memory configuration";
        return false;
    }
    mapping_bytes_ = sizeof(VioInputShmHeader) +
                     static_cast<std::size_t>(frame_slots_) * frame_slot_bytes_ +
                     static_cast<std::size_t>(imu_slots_) * imu_slot_bytes_;
    fd_ = ::shm_open(shm_name_.c_str(), O_CREAT | O_RDWR, 0660);
    if (fd_ < 0 || ::ftruncate(fd_, static_cast<off_t>(mapping_bytes_)) != 0) {
        error = "cannot create VIO shared memory: " + std::string(std::strerror(errno));
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    mapping_ = ::mmap(nullptr, mapping_bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (mapping_ == MAP_FAILED) {
        mapping_ = nullptr;
        error = "cannot map VIO shared memory: " + std::string(std::strerror(errno));
        close_mapping(fd_, mapping_, mapping_bytes_);
        return false;
    }
    header_ = new (mapping_) VioInputShmHeader{};
    header_->header_bytes = static_cast<std::uint16_t>(sizeof(VioInputShmHeader));
    header_->frame_slots = frame_slots_;
    header_->frame_slot_bytes = frame_slot_bytes_;
    header_->frame_capacity_bytes = frame_capacity_bytes_;
    header_->imu_slots = imu_slots_;
    header_->imu_slot_bytes = imu_slot_bytes_;
    header_->image_width = image_width_;
    header_->eye_height = eye_height_;
    frame_base_ = static_cast<std::uint8_t*>(mapping_) + sizeof(VioInputShmHeader);
    imu_base_ = frame_base_ + static_cast<std::size_t>(frame_slots_) * frame_slot_bytes_;
    return true;
}

void VioInputPublisher::publish_frame(const FrameSlot& source) noexcept {
    const std::uint32_t channels = source.metadata.channels;
    if (header_ == nullptr || (channels != 1U && channels != 3U) ||
        source.metadata.width == 0U || source.metadata.height < 2U ||
        source.metadata.step < source.metadata.width * channels) {
        frames_rejected_.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    const std::uint32_t source_eye_height = source.metadata.height / 2U;
    if (source_eye_height == 0U) {
        frames_rejected_.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    const std::uint64_t sequence = header_->frame_sequence.fetch_add(1U, std::memory_order_relaxed) + 1U;
    auto* slot = reinterpret_cast<VioFrameSlotHeader*>(
        frame_base_ + ((sequence - 1U) % frame_slots_) * frame_slot_bytes_);
    slot->generation.store(sequence * 2U - 1U, std::memory_order_release);
    FrameMetadata metadata = source.metadata;
    metadata.width = image_width_;
    metadata.height = eye_height_ * 2U;
    metadata.channels = 1U;
    metadata.step = image_width_;
    metadata.data_bytes = frame_capacity_bytes_;
    slot->metadata = metadata;
    auto* destination = reinterpret_cast<std::uint8_t*>(slot) + sizeof(VioFrameSlotHeader);
    const auto* input = source.data.get();
    for (std::uint32_t eye = 0; eye < 2U; ++eye) {
        for (std::uint32_t y = 0; y < eye_height_; ++y) {
            const std::uint32_t source_y = (y * source_eye_height) / eye_height_;
            const auto* input_row = input +
                static_cast<std::size_t>(eye * source_eye_height + source_y) * source.metadata.step;
            auto* output_row = destination +
                static_cast<std::size_t>(eye * eye_height_ + y) * image_width_;
            for (std::uint32_t x = 0; x < image_width_; ++x) {
                const std::uint32_t source_x = (x * source.metadata.width) / image_width_;
                if (channels == 1U) {
                    output_row[x] = input_row[source_x];
                } else {
                    const auto* pixel = input_row + static_cast<std::size_t>(source_x) * 3U;
                    const bool rgb = source.metadata.encoding == AIE_RGB8;
                    const std::uint32_t red = rgb ? pixel[0] : pixel[2];
                    const std::uint32_t green = pixel[1];
                    const std::uint32_t blue = rgb ? pixel[2] : pixel[0];
                    output_row[x] = static_cast<std::uint8_t>(
                        (77U * red + 150U * green + 29U * blue + 128U) >> 8U);
                }
            }
        }
    }
    slot->generation.store(sequence * 2U, std::memory_order_release);
    frames_published_.fetch_add(1U, std::memory_order_relaxed);
}

void VioInputPublisher::publish_imu(const ImuSample& sample) noexcept {
    if (header_ == nullptr) {
        return;
    }
    const std::uint64_t sequence = header_->imu_sequence.fetch_add(1U, std::memory_order_relaxed) + 1U;
    auto* slot = reinterpret_cast<VioImuSlot*>(
        imu_base_ + ((sequence - 1U) % imu_slots_) * imu_slot_bytes_);
    slot->generation.store(sequence * 2U - 1U, std::memory_order_release);
    slot->sample = sample;
    slot->generation.store(sequence * 2U, std::memory_order_release);
    imu_published_.fetch_add(1U, std::memory_order_relaxed);
}

VioInputStatsSnapshot VioInputPublisher::stats() const noexcept {
    return {frames_published_.load(std::memory_order_relaxed),
            frames_rejected_.load(std::memory_order_relaxed),
            imu_published_.load(std::memory_order_relaxed)};
}

VioInputReader::VioInputReader(std::string shm_name) : shm_name_(std::move(shm_name)) {}

VioInputReader::~VioInputReader() {
    void* mapping = mapping_;
    close_mapping(fd_, mapping, mapping_bytes_);
    mapping_ = nullptr;
}

bool VioInputReader::open(std::string& error) {
    if (!valid_shm_name(shm_name_)) {
        error = "VIO shared-memory name must start with '/': " + shm_name_;
        return false;
    }
    fd_ = ::shm_open(shm_name_.c_str(), O_RDONLY, 0);
    if (fd_ < 0) {
        error = "cannot open VIO shared memory: " + std::string(std::strerror(errno));
        return false;
    }
    struct stat status {};
    if (::fstat(fd_, &status) != 0 || status.st_size < static_cast<off_t>(sizeof(VioInputShmHeader))) {
        error = "invalid VIO shared-memory object";
        void* mapping = mapping_;
        close_mapping(fd_, mapping, mapping_bytes_);
        return false;
    }
    mapping_bytes_ = static_cast<std::size_t>(status.st_size);
    mapping_ = ::mmap(nullptr, mapping_bytes_, PROT_READ, MAP_SHARED, fd_, 0);
    if (mapping_ == MAP_FAILED) {
        mapping_ = nullptr;
        error = "cannot map VIO shared memory: " + std::string(std::strerror(errno));
        void* mapping = mapping_;
        close_mapping(fd_, mapping, mapping_bytes_);
        return false;
    }
    header_ = static_cast<const VioInputShmHeader*>(mapping_);
    if (header_->magic != kVioInputShmMagic || header_->version != kVioInputShmVersion ||
        header_->header_bytes != sizeof(VioInputShmHeader) || header_->frame_slots < 2U ||
        header_->imu_slots < 2U || header_->frame_slot_bytes < sizeof(VioFrameSlotHeader) ||
        header_->imu_slot_bytes < sizeof(VioImuSlot)) {
        error = "unsupported VIO shared-memory layout";
        void* mapping = mapping_;
        close_mapping(fd_, mapping, mapping_bytes_);
        mapping_ = nullptr;
        return false;
    }
    const std::size_t expected = sizeof(VioInputShmHeader) +
                                 static_cast<std::size_t>(header_->frame_slots) * header_->frame_slot_bytes +
                                 static_cast<std::size_t>(header_->imu_slots) * header_->imu_slot_bytes;
    if (mapping_bytes_ < expected) {
        error = "truncated VIO shared-memory object";
        void* mapping = mapping_;
        close_mapping(fd_, mapping, mapping_bytes_);
        mapping_ = nullptr;
        return false;
    }
    frame_base_ = static_cast<const std::uint8_t*>(mapping_) + sizeof(VioInputShmHeader);
    imu_base_ = frame_base_ + static_cast<std::size_t>(header_->frame_slots) * header_->frame_slot_bytes;
    return true;
}

bool VioInputReader::read_next_frame(VioInputFrame& frame, std::uint64_t& skipped) noexcept {
    if (header_ == nullptr) return false;
    const std::uint64_t available = header_->frame_sequence.load(std::memory_order_acquire);
    if (available == 0U) return false;
    if (next_frame_sequence_ == 0U) {
        next_frame_sequence_ = available > header_->frame_slots ? available - header_->frame_slots + 1U : 1U;
    }
    if (next_frame_sequence_ + header_->frame_slots <= available) {
        const std::uint64_t replacement = available - header_->frame_slots + 1U;
        skipped += replacement - next_frame_sequence_;
        next_frame_sequence_ = replacement;
    }
    if (next_frame_sequence_ > available) return false;
    const std::uint64_t expected = next_frame_sequence_ * 2U;
    const auto* slot = reinterpret_cast<const VioFrameSlotHeader*>(
        frame_base_ + ((next_frame_sequence_ - 1U) % header_->frame_slots) * header_->frame_slot_bytes);
    if (slot->generation.load(std::memory_order_acquire) != expected) return false;
    const FrameMetadata metadata = slot->metadata;
    if (metadata.data_bytes > header_->frame_capacity_bytes) return false;
    frame.metadata = metadata;
    frame.pixels.resize(metadata.data_bytes);
    const auto* data = reinterpret_cast<const std::uint8_t*>(slot) + sizeof(VioFrameSlotHeader);
    std::memcpy(frame.pixels.data(), data, metadata.data_bytes);
    if (slot->generation.load(std::memory_order_acquire) != expected) return false;
    ++next_frame_sequence_;
    return true;
}

bool VioInputReader::read_next_imu(ImuSample& sample, std::uint64_t& skipped) noexcept {
    if (header_ == nullptr) return false;
    const std::uint64_t available = header_->imu_sequence.load(std::memory_order_acquire);
    if (available == 0U) return false;
    if (next_imu_sequence_ == 0U) {
        next_imu_sequence_ = available > header_->imu_slots ? available - header_->imu_slots + 1U : 1U;
    }
    if (next_imu_sequence_ + header_->imu_slots <= available) {
        const std::uint64_t replacement = available - header_->imu_slots + 1U;
        skipped += replacement - next_imu_sequence_;
        next_imu_sequence_ = replacement;
    }
    if (next_imu_sequence_ > available) return false;
    const std::uint64_t expected = next_imu_sequence_ * 2U;
    const auto* slot = reinterpret_cast<const VioImuSlot*>(
        imu_base_ + ((next_imu_sequence_ - 1U) % header_->imu_slots) * header_->imu_slot_bytes);
    if (slot->generation.load(std::memory_order_acquire) != expected) return false;
    sample = slot->sample;
    if (slot->generation.load(std::memory_order_acquire) != expected) return false;
    ++next_imu_sequence_;
    return true;
}

std::uint32_t VioInputReader::image_width() const noexcept {
    return header_ == nullptr ? 0U : header_->image_width;
}

std::uint32_t VioInputReader::eye_height() const noexcept {
    return header_ == nullptr ? 0U : header_->eye_height;
}

}  // namespace fay_capture
