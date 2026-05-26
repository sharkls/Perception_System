#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_TRACKER_CONFIG_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_TRACKER_CONFIG_HPP

#include <cstdint>
#include <string>

namespace newsys
{

struct VisionTrackingConfig
{
    bool enable_tracking{false};
    std::string tracker_type{"bytetrack"};
    uint32_t tracker_buffer_size{30};
    uint32_t frame_rate{30};
    float track_high_thresh{0.6f};
    float track_low_thresh{0.1f};
    float match_thresh{0.8f};
    float new_track_thresh{0.7f};
    uint32_t class_history_len{5};
};

}  // namespace newsys

#endif
