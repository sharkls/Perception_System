#include "activity/vision_perception/tracking/bytetrack/bytetrack_output.hpp"

namespace newsys
{

std::vector<VisionDetection> ByteTrackOutputFormatter::Format(const std::vector<std::vector<float>>& tracks) const
{
    std::vector<VisionDetection> detections;
    detections.reserve(tracks.size());
    for (const auto& track : tracks)
    {
        if (track.size() < 7)
        {
            continue;
        }

        VisionDetection det;
        const float cx = track[0];
        const float cy = track[1];
        const float w = track[2];
        const float h = track[3];
        det.bbox_xyxy = {cx - w * 0.5f, cy - h * 0.5f, cx + w * 0.5f, cy + h * 0.5f};
        det.track_id = static_cast<int>(track[4]);
        det.score = track[5];
        det.class_id = static_cast<int>(track[6]);
        detections.push_back(std::move(det));
    }
    return detections;
}

}  // namespace newsys
