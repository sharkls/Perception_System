#include "activity/fusion_tracking/fusion_tracking_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"

#include <algorithm>
#include <functional>
#include <iostream>
#include <vector>

#include "VisionObjects.h"
#include "VisionObjectsPubSubTypes.h"
#include "FusionTrackingConfig.pb.h"

namespace newsys
{

bool FusionTrackingActivity::OnConfigure()
{
    if (!LoadConfig())
    {
        return false;
    }

    DdsConfig config = dds_cfg_;
    config.node_name = context().name;
    if (node().Init(config) != 0)
    {
        std::cerr << "[fusion_tracking] failed to init DDS node\n";
        return false;
    }

    if (!SetupReader())
    {
        std::cerr << "[fusion_tracking] failed to setup reader\n";
        return false;
    }

    if (!SetupWriter())
    {
        std::cerr << "[fusion_tracking] failed to setup writer\n";
        return false;
    }

    return true;
}
bool FusionTrackingActivity::OnActivate()
{
    if (reader_ != nullptr)
    {
        const bool matched = reader_->WaitForMatch(5000);
        std::cout << "[fusion_tracking] reader wait_for_match result=" << matched
                  << " matched_count=" << reader_->matched_count() << "\n";
    }
    if (writer_ != nullptr && cfg_.enable_publish)
    {
        const bool matched = writer_->WaitForMatch(5000);
        std::cout << "[fusion_tracking] writer wait_for_match result=" << matched
                  << " matched_count=" << writer_->matched_count() << "\n";
    }
    return true;
}
void FusionTrackingActivity::OnDeactivate() {}
void FusionTrackingActivity::OnShutdown()
{
    writer_.reset();
    reader_.reset();
}

bool FusionTrackingActivity::LoadConfig()
{
    newsys::config::FusionTrackingConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }
    FillDdsConfig(cfg.dds(), &dds_cfg_);
    cfg_.domain_id = cfg.dds().domain_id();
    cfg_.comm_type = cfg.dds().comm_type();
    cfg_.segment_size = cfg.dds().segment_size();
    cfg_.object_subscribe_topic = cfg.object_subscribe_topic();
    cfg_.arranged_publish_topic = cfg.arranged_publish_topic();
    cfg_.enable_publish = cfg.enable_publish();
    cfg_.min_confirm_hits = cfg.min_confirm_hits();
    cfg_.max_lost_frames = cfg.max_lost_frames();
    cfg_.sort_by_track_id = cfg.sort_by_track_id();
    return true;
}

bool FusionTrackingActivity::SetupReader()
{
    if (cfg_.object_subscribe_topic.empty())
    {
        std::cerr << "[fusion_tracking] object_subscribe_topic 不能为空\n";
        return false;
    }

    if (!node().AddTopic(cfg_.object_subscribe_topic,
            eprosima::fastdds::dds::TypeSupport(new CVisionObjectsPubSubType())))
    {
        std::cerr << "[fusion_tracking] failed to add topic " << cfg_.object_subscribe_topic << "\n";
        return false;
    }

    reader_ = node().CreateReader<CVisionObjects>(
        cfg_.object_subscribe_topic,
        std::bind(&FusionTrackingActivity::OnVisionObjects, this,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
        this);
    if (reader_ == nullptr || !reader_->Init())
    {
        std::cerr << "[fusion_tracking] failed to create reader\n";
        return false;
    }
    return true;
}

bool FusionTrackingActivity::SetupWriter()
{
    if (!cfg_.enable_publish)
    {
        return true;
    }

    if (cfg_.arranged_publish_topic.empty())
    {
        std::cerr << "[fusion_tracking] arranged_publish_topic 不能为空\n";
        return false;
    }

    if (!node().AddTopic(cfg_.arranged_publish_topic,
            eprosima::fastdds::dds::TypeSupport(new CVisionObjectsPubSubType())))
    {
        std::cerr << "[fusion_tracking] failed to add topic " << cfg_.arranged_publish_topic << "\n";
        return false;
    }

    writer_ = node().CreateWriter(cfg_.arranged_publish_topic);
    if (writer_ == nullptr || !writer_->Init())
    {
        std::cerr << "[fusion_tracking] failed to create writer\n";
        return false;
    }
    return true;
}

std::vector<FusionTrackRecord> FusionTrackingActivity::ArrangeFrameObjects(const CVisionObjects& message)
{
    const uint32_t frame_id = message.unFrameId();
    std::vector<FusionTrackRecord> arranged;
    arranged.reserve(message.vecObjectResult().size());

    for (const auto& obj : message.vecObjectResult())
    {
        if (obj.trackid() < 0)
        {
            continue;
        }

        auto& record = track_cache_[obj.trackid()];
        if (record.track_id < 0)
        {
            record.track_id = obj.trackid();
            record.first_frame = frame_id;
        }

        record.class_id = obj.classid();
        record.source = obj.ucSource();
        record.label = obj.label();
        record.x = obj.x();
        record.y = obj.y();
        record.w = obj.w();
        record.h = obj.h();
        record.yaw = obj.yaw();
        record.vx = obj.vx();
        record.vy = obj.vy();
        record.confidence = obj.confidence();
        record.fusioned_confidence = obj.fusioned_confidence();
        record.last_frame = frame_id;
        record.hit_count += 1;
        record.lost_frames = 0;
        if (record.hit_count >= cfg_.min_confirm_hits)
        {
            record.confirmed = true;
        }
    }

    PruneStaleTracks(frame_id);

    for (const auto& [track_id, record] : track_cache_)
    {
        if (!record.confirmed)
        {
            continue;
        }
        arranged.push_back(record);
    }

    if (cfg_.sort_by_track_id)
    {
        std::sort(arranged.begin(), arranged.end(), [](const FusionTrackRecord& lhs, const FusionTrackRecord& rhs) {
            return lhs.track_id < rhs.track_id;
        });
    }
    return arranged;
}

void FusionTrackingActivity::PruneStaleTracks(uint32_t frame_id)
{
    for (auto it = track_cache_.begin(); it != track_cache_.end();)
    {
        auto& record = it->second;
        if (record.last_frame != frame_id)
        {
            record.lost_frames += 1;
        }
        if (record.lost_frames > cfg_.max_lost_frames)
        {
            it = track_cache_.erase(it);
            continue;
        }
        ++it;
    }
}

void FusionTrackingActivity::PublishArrangedObjects(uint32_t frame_id, uint64_t timestamp, uint8_t camera_id,
                                                    const std::vector<FusionTrackRecord>& arranged_tracks)
{
    if (!cfg_.enable_publish || writer_ == nullptr)
    {
        return;
    }

    CVisionObjects msg;
    msg.unFrameId(frame_id);
    msg.lTimeStamp(timestamp);
    msg.ucCameraId(camera_id);
    msg.unObjectCount(static_cast<uint32_t>(arranged_tracks.size()));

    for (const auto& track : arranged_tracks)
    {
        CVisionObject obj;
        obj.trackid(track.track_id);
        obj.classid(track.class_id);
        obj.ucSource(track.source);
        obj.label(track.label);
        obj.x(track.x);
        obj.y(track.y);
        obj.w(track.w);
        obj.h(track.h);
        obj.yaw(track.yaw);
        obj.vx(track.vx);
        obj.vy(track.vy);
        obj.confidence(track.confidence);
        obj.fusioned_confidence(track.fusioned_confidence);
        msg.vecObjectResult().push_back(obj);
    }

    const int ret = writer_->SendMessage(&msg);
    if (ret != 0)
    {
        std::cerr << "[fusion_tracking] failed to publish arranged objects ret=" << ret << "\n";
    }
}

void FusionTrackingActivity::OnVisionObjects(const CVisionObjects& message, const DdsMessageInfo& info, void*)
{
    try
    {
        std::cout << "[fusion_tracking] recv frame=" << message.unFrameId()
                  << " camera=" << static_cast<int>(message.ucCameraId())
                  << " objects=" << message.unObjectCount()
                  << " topic=" << info.topic_name << "\n";

        auto arranged = ArrangeFrameObjects(message);
        std::cout << "[fusion_tracking] arranged objects=" << arranged.size() << "\n";
        for (const auto& track : arranged)
        {
            std::cout << "  - track_id=" << track.track_id
                      << " class_id=" << track.class_id
                      << " score=" << track.confidence
                      << " box=(" << track.x << ", " << track.y << ", " << track.w << ", " << track.h << ")\n";
        }

        PublishArrangedObjects(message.unFrameId(), message.lTimeStamp(), message.ucCameraId(), arranged);
    }
    catch (const std::exception& ex)
    {
        std::cerr << "[fusion_tracking] exception while decoding VisionObjects: "
                  << ex.what() << "\n";
    }
}

}  // namespace newsys

int main()
{
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/fusion_tracking.cfg");
    newsys::FusionTrackingActivity activity({ "fusion_tracking_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
