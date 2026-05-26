#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_COMMON_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_COMMON_HPP

#include <array>
#include <cstddef>
#include <cstdint>

namespace newsys
{

struct ByteTrackDetection
{
    std::array<float, 4> bbox_xyxy{0.0f, 0.0f, 0.0f, 0.0f};
    float score{0.0f};
    int class_id{-1};
    std::size_t source_index{0};
};

struct ByteTrackItem
{
    int track_id{0};
    std::array<float, 4> bbox_xyxy{0.0f, 0.0f, 0.0f, 0.0f};
    float score{0.0f};
    int class_id{-1};
    uint32_t age{0};
    uint32_t missed{0};
};

struct ByteTrackMatch
{
    std::size_t track_index{0};
    std::size_t det_index{0};
    float iou{0.0f};
};

}  // namespace newsys

#endif
