#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_LIFECYCLE_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_TRACKING_BYTETRACK_LIFECYCLE_HPP

#include <vector>

#include "activity/vision_perception/tracking/bytetrack/bytetrack_common.hpp"
#include "activity/vision_perception/tracking/tracker_config.hpp"

namespace newsys
{

class ByteTrackLifecycle
{
public:
    void Age(std::vector<ByteTrackItem>* tracked, std::vector<ByteTrackItem>* lost) const;
    void MoveUnmatchedToLost(std::vector<ByteTrackItem>* tracked,
                             std::vector<ByteTrackItem>* lost,
                             const std::vector<std::size_t>& unmatched_tracks,
                             const VisionTrackingConfig& config) const;
    void CreateNewTracks(std::vector<ByteTrackItem>* tracked,
                         int* next_track_id,
                         const std::vector<ByteTrackDetection>& detections,
                         const std::vector<std::size_t>& unmatched_detections,
                         const VisionTrackingConfig& config) const;
    void PruneLost(std::vector<ByteTrackItem>* lost, const VisionTrackingConfig& config) const;
};

}  // namespace newsys

#endif
