#include "activity/vision_perception/tracking/bytetrack/bytetrack_association.hpp"

#include <algorithm>

namespace newsys
{

namespace
{

float IoU(const std::array<float, 4>& lhs, const std::array<float, 4>& rhs)
{
    const float x1 = std::max(lhs[0], rhs[0]);
    const float y1 = std::max(lhs[1], rhs[1]);
    const float x2 = std::min(lhs[2], rhs[2]);
    const float y2 = std::min(lhs[3], rhs[3]);
    const float w = std::max(0.0f, x2 - x1);
    const float h = std::max(0.0f, y2 - y1);
    const float inter = w * h;
    const float area_l = std::max(0.0f, lhs[2] - lhs[0]) * std::max(0.0f, lhs[3] - lhs[1]);
    const float area_r = std::max(0.0f, rhs[2] - rhs[0]) * std::max(0.0f, rhs[3] - rhs[1]);
    const float denom = area_l + area_r - inter;
    return denom <= 0.0f ? 0.0f : inter / denom;
}

}  // namespace

ByteTrackAssociationResult ByteTrackAssociation::Match(const std::vector<ByteTrackItem>& tracks,
                                                       const std::vector<ByteTrackDetection>& detections,
                                                       const VisionTrackingConfig& config,
                                                       float min_score) const
{
    ByteTrackAssociationResult result;
    std::vector<bool> track_used(tracks.size(), false);
    std::vector<bool> det_used(detections.size(), false);

    bool progress = true;
    while (progress)
    {
        progress = false;
        float best_iou = config.match_thresh;
        std::size_t best_track = 0;
        std::size_t best_det = 0;
        bool found = false;

        for (std::size_t ti = 0; ti < tracks.size(); ++ti)
        {
            if (track_used[ti])
            {
                continue;
            }
            for (std::size_t di = 0; di < detections.size(); ++di)
            {
                if (det_used[di] || detections[di].score < min_score)
                {
                    continue;
                }
                if (tracks[ti].class_id != detections[di].class_id)
                {
                    continue;
                }
                const float iou = IoU(tracks[ti].bbox_xyxy, detections[di].bbox_xyxy);
                if (iou > best_iou)
                {
                    best_iou = iou;
                    best_track = ti;
                    best_det = di;
                    found = true;
                }
            }
        }

        if (found)
        {
            track_used[best_track] = true;
            det_used[best_det] = true;
            result.matches.push_back({best_track, best_det, best_iou});
            progress = true;
        }
    }

    for (std::size_t ti = 0; ti < tracks.size(); ++ti)
    {
        if (!track_used[ti])
        {
            result.unmatched_tracks.push_back(ti);
        }
    }
    for (std::size_t di = 0; di < detections.size(); ++di)
    {
        if (!det_used[di])
        {
            result.unmatched_detections.push_back(di);
        }
    }
    return result;
}

}  // namespace newsys
