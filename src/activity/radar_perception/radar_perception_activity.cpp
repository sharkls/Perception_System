#include "activity/radar_perception/radar_perception_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"

#include <iostream>

#include "CSyncSensorFrameDataPubSubTypes.h"
#include "RadarPerceptionConfig.pb.h"

namespace newsys
{

bool RadarPerceptionActivity::OnConfigure()
{
    if (!LoadConfig())
    {
        return false;
    }

    DdsConfig config = dds_cfg_;
    config.node_name = context().name;
    if (node().Init(config) != 0)
    {
        std::cerr << "[radar_perception] failed to init DDS node\n";
        return false;
    }

    if (!node().AddTopic(cfg_.radar_subscribe_topic,
            eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
    {
        std::cerr << "[radar_perception] failed to add topic " << cfg_.radar_subscribe_topic << "\n";
        return false;
    }

    reader_ = node().CreateReader<CSyncSensorFrameData>(
        cfg_.radar_subscribe_topic,
        std::bind(&RadarPerceptionActivity::OnSyncMessage, this,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
        this);
    if (reader_ == nullptr || !reader_->Init())
    {
        std::cerr << "[radar_perception] failed to create reader\n";
        return false;
    }

    return true;
}
bool RadarPerceptionActivity::OnActivate() { return true; }
void RadarPerceptionActivity::OnDeactivate() {}
void RadarPerceptionActivity::OnShutdown()
{
    reader_.reset();
}

bool RadarPerceptionActivity::LoadConfig()
{
    newsys::config::RadarPerceptionConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }
    FillDdsConfig(cfg.dds(), &dds_cfg_);
    cfg_.domain_id = dds_cfg_.domain_id;
    cfg_.comm_type = cfg.dds().comm_type();
    cfg_.segment_size = dds_cfg_.segment_size;
    cfg_.radar_subscribe_topic = cfg.topic().radar_subscribe_topic();
    cfg_.object_publish_topic = cfg.topic().object_publish_topic();
    return true;
}

void RadarPerceptionActivity::OnSyncMessage(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    ++recv_count_;
    const auto& batch = message.radar_batch();
    std::cout << "[radar_perception] recv_count=" << recv_count_
              << " frame=" << message.base_info().unFrameId()
              << " radar_count=" << batch.unRadarCount()
              << " topic=" << info.topic_name;

    if (!batch.vecRadarFrames().empty())
    {
        const auto& frame = batch.vecRadarFrames().front();
        std::cout << " first_radar=" << frame.strRadarName()
                  << " detections=" << frame.unDetectionCount();
    }

    std::cout << "\n";
}

}  // namespace newsys

int main()
{
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/radar_perception.cfg");
    newsys::RadarPerceptionActivity activity({ "radar_perception_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
