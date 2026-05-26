#include "activity/vision_perception/tracking/bytetrack_tracker.hpp"

#include <eigen3/Eigen/Dense>

#include "BYTETracker.h"

namespace newsys
{

ByteTrackTracker::~ByteTrackTracker() = default;

bool ByteTrackTracker::Init(const VisionTrackingConfig& config)
{
    config_ = config;
    if (config_.tracker_buffer_size == 0)
    {
        config_.tracker_buffer_size = 30;
    }
    if (config_.frame_rate == 0)
    {
        config_.frame_rate = 30;
    }
    core_ = std::make_unique<BYTETracker>(
        static_cast<int>(config_.tracker_buffer_size),
        static_cast<int>(config_.frame_rate),
        config_.track_high_thresh,
        config_.track_low_thresh,
        config_.match_thresh,
        config_.new_track_thresh,
        static_cast<int>(config_.class_history_len));
    return true;
}

bool ByteTrackTracker::Update(const VisionFrameContext&, VisionDetections* detections)
{
    if (detections == nullptr || core_ == nullptr)
    {
        return false;
    }

    std::vector<Eigen::VectorXf> dets;
    std::vector<float> scores;
    std::vector<int> clss;
    dets.reserve(detections->objects.size());
    scores.reserve(detections->objects.size());
    clss.reserve(detections->objects.size());
    for (std::size_t i = 0; i < detections->objects.size(); ++i)
    {
        const auto& det = detections->objects[i];
        const bool valid = det.bbox_xyxy[2] > det.bbox_xyxy[0] && det.bbox_xyxy[3] > det.bbox_xyxy[1];
        if (valid && det.score >= config_.track_low_thresh)
        {
            Eigen::VectorXf tlwh(4);
            tlwh[0] = det.bbox_xyxy[0];
            tlwh[1] = det.bbox_xyxy[1];
            tlwh[2] = det.bbox_xyxy[2] - det.bbox_xyxy[0];
            tlwh[3] = det.bbox_xyxy[3] - det.bbox_xyxy[1];
            dets.push_back(tlwh);
            scores.push_back(det.score);
            clss.push_back(det.class_id);
        }
    }

    const auto results = core_->update(dets, scores, clss);
    detections->objects = output_.Format(results);
    detections->object_count = static_cast<uint32_t>(detections->objects.size());
    detections->tracking_enabled = true;
    detections->tracking_backend = Name();
    return true;
}

}  // namespace newsys
