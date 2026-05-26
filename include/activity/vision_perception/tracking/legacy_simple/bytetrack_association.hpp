#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_ASSOCIATION_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_ASSOCIATION_HPP

#include <vector>

#include "activity/vision_perception/tracking/bytetrack/bytetrack_common.hpp"
#include "activity/vision_perception/tracking/tracker_config.hpp"

namespace newsys
{

struct ByteTrackAssociationResult
{
    std::vector<ByteTrackMatch> matches;
    std::vector<std::size_t> unmatched_tracks;
    std::vector<std::size_t> unmatched_detections;
};

class ByteTrackAssociation
{
public:
    ByteTrackAssociationResult Match(const std::vector<ByteTrackItem>& tracks,
                                     const std::vector<ByteTrackDetection>& detections,
                                     const VisionTrackingConfig& config,
                                     float min_score) const;
};

}  // namespace newsys

#endif
