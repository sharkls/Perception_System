#ifndef NEW_SYSTEM_ACTIVITY_SENSOR_HUB_SENSOR_HUB_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_SENSOR_HUB_SENSOR_HUB_ACTIVITY_HPP

#include <atomic>
#include <cstdint>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "activity/base/activity_base.hpp"
#include "activity/sensor_hub/camera/camera_source.hpp"
#include "activity/sensor_hub/lidar/rs_lidar_source.hpp"
#include "activity/sensor_hub/sensor_types.hpp"
#include "CSyncSensorFrameData.h"
#include "core/fastdds/dds_writer.hpp"

namespace newsys
{

class SensorHubActivity final : public ActivityBase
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
    bool ValidateConfig() const;
    bool ValidateCameraConfig(const SensorHubCameraConfig& cfg) const;
    bool ValidateLidarConfig(const SensorHubLidarConfig& cfg) const;
    bool SetupPublisher();
    bool StartCameraSources();
    void StopCameraSources();
    bool StartLidarSource();
    void StopLidarSource();
    bool StartAggregateThread();
    void StopAggregateThread();
    void AggregateThreadFunc();
    void PublishLidarFrame(const CSyncLidarFrameData& frame);
    void OnCameraFrame(const CSyncCameraFrameData& video_msg);
    uint64_t NowMs() const;

    std::atomic<bool> running_{false};
    std::atomic<bool> aggregate_running_{false};
    std::thread aggregate_thread_;
    std::condition_variable aggregate_cv_;
    std::mutex aggregate_mutex_;
    std::atomic<uint64_t> aggregate_seq_{0};
    std::atomic<uint64_t> published_seq_{0};
    std::shared_ptr<DdsWriter> sync_camera_writer_{nullptr};
    std::shared_ptr<DdsWriter> sync_lidar_writer_{nullptr};
    DdsConfig dds_cfg_;
    std::vector<SensorHubCameraConfig> camera_cfgs_;
    std::vector<std::unique_ptr<CameraSource>> camera_sources_;
    std::string camera_sync_topic_;
    SensorHubLidarConfig lidar_cfg_;
    std::string lidar_sync_topic_;
    std::unique_ptr<RsLidarSource> lidar_source_;
};

}  // namespace newsys

#endif
