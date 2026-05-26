#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_ITRACKER_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_ITRACKER_HPP

#include <memory>
#include <string>

#include "activity/vision_perception/idetector.hpp"
#include "activity/vision_perception/tracking/tracker_config.hpp"

namespace newsys
{

class ITracker
{
public:
    virtual ~ITracker() = default;

    virtual std::string Name() const = 0;
    virtual bool Init(const VisionTrackingConfig& config) = 0;
    virtual bool Update(const VisionFrameContext& frame, VisionDetections* detections) = 0;
};

using TrackerPtr = std::unique_ptr<ITracker>;

}  // namespace newsys

#endif
