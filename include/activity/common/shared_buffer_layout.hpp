#ifndef NEW_SYSTEM_ACTIVITY_COMMON_SHARED_BUFFER_LAYOUT_HPP
#define NEW_SYSTEM_ACTIVITY_COMMON_SHARED_BUFFER_LAYOUT_HPP

#include <cstdint>

namespace newsys
{

constexpr uint32_t kSharedBufferMagic = 0x4E535942U;  // "NSYB"
constexpr uint16_t kSharedBufferVersion = 1U;
constexpr uint16_t kSharedBufferTypeLidarPoints = 1U;

struct SharedBufferHeader
{
    uint32_t magic{kSharedBufferMagic};
    uint16_t version{kSharedBufferVersion};
    uint16_t buffer_type{kSharedBufferTypeLidarPoints};
    uint64_t sequence{0};
    uint64_t frame_id{0};
    uint64_t timestamp_ms{0};
    uint32_t point_count{0};
    uint32_t point_dim{0};
    uint32_t payload_bytes{0};
    uint32_t reserved{0};
};

}  // namespace newsys

#endif
