#ifndef NEW_SYSTEM_ACTIVITY_RADAR_PERCEPTION_RADAR_PERCEPTION_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_RADAR_PERCEPTION_RADAR_PERCEPTION_ACTIVITY_HPP

#include <cstdint>
#include <memory>
#include <string>

#include "activity/base/activity_base.hpp"
#include "CSyncSensorFrameData.h"
#include "core/fastdds/dds_reader.hpp"

namespace newsys
{

struct RadarPerceptionConfig
{
    uint32_t domain_id{0};
    std::string comm_type{"shm"};
    uint32_t segment_size{32 * 1024 * 1024};
    std::string radar_subscribe_topic{"/sensor_hub/radar/sync_frame"};
    std::string object_publish_topic{"/radar/objects"};
};

class RadarPerceptionActivity final : public ActivityBase
{
public:
    using ActivityBase::ActivityBase;

protected:
    bool OnConfigure() override;
    bool OnActivate() override;
    void OnDeactivate() override;
    void OnShutdown() override;

private:
    bool LoadConfig();
    void OnSyncMessage(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    RadarPerceptionConfig cfg_;
    DdsConfig dds_cfg_;
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> reader_{nullptr};
    uint32_t recv_count_{0};
};

}  // namespace newsys

#endif
