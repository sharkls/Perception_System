#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_TRACKER_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_TRACKER_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "BYTETracker.h"
#include "activity/vision_perception/tracking/bytetrack/bytetrack_output.hpp"
#include "activity/vision_perception/tracking/itracker.hpp"

namespace newsys
{

class ByteTrackTracker final : public ITracker
{
public:
    ~ByteTrackTracker() override;
    std::string Name() const override { return "bytetrack"; }
    bool Init(const VisionTrackingConfig& config) override;
    bool Update(const VisionFrameContext& frame, VisionDetections* detections) override;

private:
    VisionTrackingConfig config_;
    std::unique_ptr<BYTETracker> core_;
    ByteTrackOutputFormatter output_;
};

}  // namespace newsys

#endif
