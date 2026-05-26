#ifndef NEW_SYSTEM_ACTIVITY_TIME_SYNC_TIME_SYNC_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_TIME_SYNC_TIME_SYNC_ACTIVITY_HPP

#include <atomic>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "activity/base/activity_base.hpp"
#include "activity/common/activity_cli.hpp"
#include "CSyncSensorFrameData.h"
#include "core/fastdds/dds_reader.hpp"
#include "core/fastdds/dds_writer.hpp"

namespace newsys
{

struct TimeSyncConfig
{
    std::string camera_subscribe_topic{"/sensor_hub/camera/sync_frame"};
    std::string lidar_subscribe_topic{"/sensor_hub/lidar/sync_frame"};
    std::string radar_subscribe_topic{"/sensor_hub/radar/sync_frame"};
    std::string imu_subscribe_topic{"/sensor_hub/imu/sync_frame"};
    std::string publish_topic{"/time_sync/context"};
    uint32_t camera_queue_size{8};
    uint32_t lidar_queue_size{8};
    uint32_t radar_queue_size{8};
    uint32_t imu_queue_size{8};
    uint32_t sync_window_ms{50};
};

class TimeSyncActivity final : public ActivityBase
{
public:
    using ActivityBase::ActivityBase;

protected:
    bool OnConfigure() override;
    bool OnActivate() override;
    void OnDeactivate() override;
    void OnShutdown() override;

private:
    enum class SensorKind : uint8_t
    {
        Camera = 1,
        Lidar = 2,
        Radar = 3,
        Imu = 4
    };

    struct TimedMessage
    {
        uint64_t timestamp_ms{0};
        CSyncSensorFrameData message;
    };

    bool LoadConfig();
    bool SetupPublisher();
    bool SetupReaders();
    void OnCameraCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    void OnLidarCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    void OnRadarCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    void OnImuCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    void StoreMessage(SensorKind kind, const CSyncSensorFrameData& message);
    void PublishSynchronizedFrameFromLidar(const CSyncSensorFrameData& lidar_message);
    void PruneQueue(std::deque<TimedMessage>* queue, uint32_t max_size);
    void PruneQueueByTimestamp(std::deque<TimedMessage>* queue, uint64_t min_timestamp_ms);
    const TimedMessage* FindClosestWithinWindow(const std::deque<TimedMessage>& queue, uint64_t target_ts) const;

    std::atomic<bool> running_{false};
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> camera_reader_{nullptr};
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> lidar_reader_{nullptr};
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> radar_reader_{nullptr};
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> imu_reader_{nullptr};
    std::shared_ptr<DdsWriter> writer_{nullptr};
    std::mutex queue_mutex_;
    std::deque<TimedMessage> camera_queue_;
    std::deque<TimedMessage> lidar_queue_;
    std::deque<TimedMessage> radar_queue_;
    std::deque<TimedMessage> imu_queue_;
    uint32_t recv_count_camera_{0};
    uint32_t recv_count_lidar_{0};
    uint32_t recv_count_radar_{0};
    uint32_t recv_count_imu_{0};
    uint32_t publish_count_{0};
    DdsConfig dds_cfg_;
    TimeSyncConfig cfg_;
};

}  // namespace newsys

#endif
