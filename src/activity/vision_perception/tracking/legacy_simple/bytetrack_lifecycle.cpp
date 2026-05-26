#include "activity/vision_perception/tracking/bytetrack/bytetrack_lifecycle.hpp"

#include <algorithm>

namespace newsys
{

void ByteTrackLifecycle::Age(std::vector<ByteTrackItem>* tracked, std::vector<ByteTrackItem>* lost) const
{
    if (tracked != nullptr)
    {
        for (auto& track : *tracked)
        {
            track.age += 1;
        }
    }
    if (lost != nullptr)
    {
        for (auto& track : *lost)
        {
            track.age += 1;
        }
    }
}

void ByteTrackLifecycle::MoveUnmatchedToLost(std::vector<ByteTrackItem>* tracked,
                                             std::vector<ByteTrackItem>* lost,
                                             const std::vector<std::size_t>& unmatched_tracks,
                                             const VisionTrackingConfig& config) const
{
    if (tracked == nullptr || lost == nullptr)
    {
        return;
    }

    std::vector<ByteTrackItem> still_tracked;
    still_tracked.reserve(tracked->size());
    std::vector<bool> unmatched_mask(tracked->size(), false);
    for (const auto idx : unmatched_tracks)
    {
        if (idx < unmatched_mask.size())
        {
            unmatched_mask[idx] = true;
        }
    }

    for (std::size_t i = 0; i < tracked->size(); ++i)
    {
        auto track = (*tracked)[i];
        if (!unmatched_mask[i])
        {
            still_tracked.push_back(track);
            continue;
        }

        track.missed += 1;
        if (track.missed <= config.tracker_buffer_size)
        {
            lost->push_back(track);
        }
    }

    *tracked = std::move(still_tracked);
}

void ByteTrackLifecycle::CreateNewTracks(std::vector<ByteTrackItem>* tracked,
                                        int* next_track_id,
                                        const std::vector<ByteTrackDetection>& detections,
                                        const std::vector<std::size_t>& unmatched_detections,
                                        const VisionTrackingConfig& config) const
{
    if (tracked == nullptr || next_track_id == nullptr)
    {
        return;
    }

    for (const auto det_idx : unmatched_detections)
    {
        if (det_idx >= detections.size())
        {
            continue;
        }
        const auto& det = detections[det_idx];
        if (det.score < config.new_track_thresh)
        {
            continue;
        }

        ByteTrackItem track;
        track.track_id = (*next_track_id)++;
        track.bbox_xyxy = det.bbox_xyxy;
        track.score = det.score;
        track.class_id = det.class_id;
        track.age = 1;
        track.missed = 0;
        tracked->push_back(track);
    }
}

void ByteTrackLifecycle::PruneLost(std::vector<ByteTrackItem>* lost, const VisionTrackingConfig& config) const
{
    if (lost == nullptr)
    {
        return;
    }

    lost->erase(
        std::remove_if(lost->begin(), lost->end(), [&](const ByteTrackItem& track) {
            return track.missed > config.tracker_buffer_size;
        }),
        lost->end());
}

}  // namespace newsys
