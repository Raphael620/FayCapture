#pragma once

#include <cstdint>

namespace fay_capture {

constexpr std::uint32_t kStereoRecordMagic = 0x4D415246U;  // "FRAM"
constexpr std::uint32_t kImuRecordMagic = 0x31554D49U;     // "IMU1"
constexpr std::uint32_t kFormatVersion = 1U;

#pragma pack(push, 1)
struct StreamFileHeader {
    char magic[8];
    std::uint32_t version;
    std::uint32_t header_bytes;
    std::uint64_t created_unix_ns;
    std::uint64_t reserved[5];
};

struct ImageRecordHeader {
    std::uint32_t magic;
    std::uint16_t version;
    std::uint16_t header_bytes;
    std::uint64_t stream_sequence;
    std::uint64_t sensor_timestamp_ns;
    std::uint64_t host_monotonic_ns;
    std::int32_t sdk_sequence;
    std::int32_t device_id;
    std::uint32_t width;
    std::uint32_t height;
    std::uint32_t channels;
    std::int16_t encoding;
    std::uint16_t reserved0;
    std::uint32_t step;
    std::uint32_t data_bytes;
    std::uint64_t reserved1;
};

struct ImuRecord {
    std::uint32_t magic;
    std::uint16_t version;
    std::uint16_t record_bytes;
    std::uint64_t stream_sequence;
    std::uint64_t sensor_timestamp_ns;
    std::uint64_t host_monotonic_ns;
    double gyro[3];
    double acc[3];
};
#pragma pack(pop)

static_assert(sizeof(StreamFileHeader) == 64U, "Unexpected stream header layout");
static_assert(sizeof(ImageRecordHeader) == 72U, "Unexpected image header layout");
static_assert(sizeof(ImuRecord) == 80U, "Unexpected IMU record layout");

}  // namespace fay_capture
