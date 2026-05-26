#include "activity/vision_perception/tracking/tracker_factory.hpp"

#include "activity/vision_perception/tracking/bytetrack_tracker.hpp"

namespace newsys
{

TrackerPtr TrackerFactory::Create(const std::string& tracker_type)
{
    if (tracker_type == "bytetrack")
    {
        return std::make_unique<ByteTrackTracker>();
    }
    return nullptr;
}

}  // namespace newsys
