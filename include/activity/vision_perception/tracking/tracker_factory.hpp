#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_TRACKER_FACTORY_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_TRACKER_FACTORY_HPP

#include <memory>
#include <string>

#include "activity/vision_perception/tracking/itracker.hpp"

namespace newsys
{

class TrackerFactory
{
public:
    static TrackerPtr Create(const std::string& tracker_type);
};

}  // namespace newsys

#endif
