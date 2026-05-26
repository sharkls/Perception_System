#ifndef NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_LIDAR_PERCEPTION_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_LIDAR_PERCEPTION_ACTIVITY_HPP

#include <cstdint>
#include <memory>
#include <string>

#include "activity/base/activity_base.hpp"
#include "activity/common/local_buffer_registry.hpp"
#include "activity/lidar_perception/centerpoint/centerpoint_adapter.hpp"
#include "activity/lidar_perception/Patchwork++/patchworkpp_ground_filter.hpp"
#include "activity/lidar_perception/pointpillar/pointpillars_adapter.hpp"
#include "core/fastdds/dds_writer.hpp"
#include "CSyncSensorFrameData.h"
#include "core/fastdds/dds_reader.hpp"

namespace newsys
{

struct LidarPerceptionConfig
{
    uint32_t domain_id{0};
    std::string comm_type{"shm"};
    uint32_t segment_size{32 * 1024 * 1024};
    std::string lidar_subscribe_topic{"/time_sync/context"};
    std::string object_publish_topic{"/lidar/objects"};
    bool enable_local_buffer{true};
    std::string registry_socket_path{"/tmp/new_system_buffer_registry_lidar.sock"};
    bool enable_ground_removal{false};
    std::string ground_filter_method{"patchworkpp"};
    PatchworkppGroundFilterConfig ground_filter_cfg;
    std::string model_path;
    float score_threshold{0.5F};
    uint32_t max_points{200000};
    std::string inference_backend{"pointpillars"};
};

class LidarPerceptionActivity final : public ActivityBase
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
    bool SetupPublisher();
    bool SetupGroundFilter();
    bool SetupPointPillars();
    bool SetupCenterPoint();
    void PublishResult(const CSyncSensorFrameData& message,
                       const std::vector<pointpillar::lidar::BoundingBox>& boxes);
    void PublishResult(const CSyncSensorFrameData& message,
                       const std::vector<CenterPointBox>& boxes);
    int AcquireLocalBufferFd(const std::string& socket_path, const std::string& token) const;
    bool ReleaseLocalBufferToken(const std::string& socket_path, const std::string& token) const;
    void OnSyncMessage(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    LidarPerceptionConfig cfg_;
    DdsConfig dds_cfg_;
    LocalBufferRegistryClient buffer_registry_client_;
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> reader_{nullptr};
    std::shared_ptr<DdsWriter> writer_{nullptr};
    PointPillarsAdapter pointpillars_;
    CenterPointAdapter centerpoint_;
    PatchworkppGroundFilter ground_filter_;
    uint32_t recv_count_{0};
};

}  // namespace newsys

#endif
