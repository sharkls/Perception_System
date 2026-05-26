#ifndef NEW_SYSTEM_ACTIVITY_SENSOR_HUB_LIDAR_RS_LIDAR_SOURCE_HPP
#define NEW_SYSTEM_ACTIVITY_SENSOR_HUB_LIDAR_RS_LIDAR_SOURCE_HPP

#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/msg/point_cloud_msg.hpp>
#include <rs_driver/utility/sync_queue.hpp>

#include "CSyncSensorFrameData.h"
#include "activity/common/local_buffer_registry.hpp"
#include "activity/sensor_hub/sensor_types.hpp"

namespace newsys
{

using LidarPointType = PointXYZIRT;
using LidarPointCloud = PointCloudT<LidarPointType>;

class RsLidarSource
{
public:
    using LidarFrameCallback = std::function<void(const CSyncLidarFrameData&)>;

    explicit RsLidarSource(const SensorHubLidarConfig& cfg);
    ~RsLidarSource();

    RsLidarSource(const RsLidarSource&) = delete;
    RsLidarSource& operator=(const RsLidarSource&) = delete;

    bool Start(const LidarFrameCallback& callback);
    void Stop();
    const SensorHubLidarConfig& config() const { return cfg_; }

private:
    using RsDriver = robosense::lidar::LidarDriver<LidarPointCloud>;
    struct SharedBufferSlot
    {
        int fd{-1};
        void* mapped{nullptr};
        std::size_t capacity_bytes{0};
        std::string token;
        uint64_t sequence_counter{0};
    };

    void FillSyncLidarFrame(CSyncLidarFrameData* dst, const std::shared_ptr<LidarPointCloud>& cloud, uint32_t frame_id);
    bool EnsureSharedBufferSlot(std::size_t slot_index, std::size_t required_bytes);
    void ReleaseSharedBuffers();
    std::shared_ptr<LidarPointCloud> AcquireCloudBuffer();
    void OnPointCloud(std::shared_ptr<LidarPointCloud> cloud);
    void OnException(const robosense::lidar::Error& error);
    void ProcessThreadFunc();

    SensorHubLidarConfig cfg_;
    LidarFrameCallback frame_callback_;
    std::unique_ptr<RsDriver> driver_;
    std::thread process_thread_;
    std::atomic<bool> running_{false};
    std::atomic<uint32_t> frame_id_{0};
    robosense::lidar::SyncQueue<std::shared_ptr<LidarPointCloud>> free_cloud_queue_;
    robosense::lidar::SyncQueue<std::shared_ptr<LidarPointCloud>> stuffed_cloud_queue_;
    mutable std::vector<SharedBufferSlot> shared_buffer_slots_;
    LocalBufferRegistryServer buffer_registry_server_;
};

}  // namespace newsys

#endif
