#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_OUTPUT_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_OUTPUT_HPP

#include <vector>

#include "activity/vision_perception/idetector.hpp"

namespace newsys
{

class ByteTrackOutputFormatter
{
public:
    std::vector<VisionDetection> Format(const std::vector<std::vector<float>>& tracks) const;
};

}  // namespace newsys

#endif
