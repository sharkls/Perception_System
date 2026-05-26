#include "activity/time_sync/time_sync_activity.hpp"

#include <cmath>
#include <iostream>

#include "CSyncSensorFrameData.h"
#include "CSyncSensorFrameDataPubSubTypes.h"
#include "TimeSyncConfig.pb.h"
#include "activity/common/proto_config_loader.hpp"

namespace newsys
{

namespace
{

constexpr uint8_t kValidCameraMask = 1U << 0;
constexpr uint8_t kValidLidarMask = 1U << 1;
constexpr uint8_t kValidRadarMask = 1U << 2;
constexpr uint8_t kValidImuMask = 1U << 3;

}  // namespace

bool TimeSyncActivity::OnConfigure()
{
    if (!LoadConfig())
    {
        std::cerr << "[time_sync] failed to load config from " << context().config_path << "\n";
        return false;
    }

    DdsConfig config = dds_cfg_;
    config.node_name = context().name;

    if (node().Init(config) != 0)
    {
        std::cerr << "[time_sync] failed to init DDS node\n";
        return false;
    }

    if (!SetupPublisher())
    {
        return false;
    }

    return SetupReaders();
}

bool TimeSyncActivity::OnActivate()
{
    running_.store(true);
    if (writer_ != nullptr)
    {
        const bool matched = writer_->WaitForMatch(5000);
        std::cout << "[time_sync] writer wait_for_match result=" << matched
                  << " matched_count=" << writer_->matched_count()
                  << " topic=" << cfg_.publish_topic << "\n";
    }
    return true;
}

void TimeSyncActivity::OnDeactivate()
{
    running_.store(false);
}

void TimeSyncActivity::OnShutdown()
{
    OnDeactivate();
    camera_reader_.reset();
    lidar_reader_.reset();
    radar_reader_.reset();
    imu_reader_.reset();
    writer_.reset();
}

bool TimeSyncActivity::LoadConfig()
{
    newsys::config::TimeSyncConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }

    FillDdsConfig(cfg.dds(), &dds_cfg_);
    cfg_.camera_subscribe_topic = !cfg.topic().camera_sync_subscribe_topic().empty()
        ? cfg.topic().camera_sync_subscribe_topic()
        : (!cfg.topic().sync_schema_subscribe_topic().empty()
            ? cfg.topic().sync_schema_subscribe_topic()
            : cfg.topic().camera_subscribe_topic());
    cfg_.lidar_subscribe_topic = cfg.topic().lidar_sync_subscribe_topic().empty()
        ? "/sensor_hub/lidar/sync_frame"
        : cfg.topic().lidar_sync_subscribe_topic();
    cfg_.radar_subscribe_topic = cfg.topic().radar_sync_subscribe_topic().empty()
        ? "/sensor_hub/radar/sync_frame"
        : cfg.topic().radar_sync_subscribe_topic();
    cfg_.imu_subscribe_topic = cfg.topic().imu_sync_subscribe_topic().empty()
        ? "/sensor_hub/imu/sync_frame"
        : cfg.topic().imu_sync_subscribe_topic();
    cfg_.publish_topic = cfg.topic().sync_context_publish_topic().empty()
        ? "/time_sync/context"
        : cfg.topic().sync_context_publish_topic();
    cfg_.camera_queue_size = cfg.sync_policy().camera_queue_size() == 0 ? 8U : cfg.sync_policy().camera_queue_size();
    cfg_.lidar_queue_size = cfg.sync_policy().lidar_queue_size() == 0 ? 8U : cfg.sync_policy().lidar_queue_size();
    cfg_.radar_queue_size = cfg.sync_policy().radar_queue_size() == 0 ? 8U : cfg.sync_policy().radar_queue_size();
    cfg_.imu_queue_size = cfg.sync_policy().imu_queue_size() == 0 ? 8U : cfg.sync_policy().imu_queue_size();
    cfg_.sync_window_ms = cfg.sync_policy().sync_window_ms() == 0 ? 50U : cfg.sync_policy().sync_window_ms();
    return true;
}

bool TimeSyncActivity::SetupPublisher()
{
    if (!node().AddTopic(cfg_.publish_topic,
            eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
    {
        std::cerr << "[time_sync] failed to add publish topic " << cfg_.publish_topic << "\n";
        return false;
    }

    writer_ = node().CreateWriter(cfg_.publish_topic);
    if (writer_ == nullptr || !writer_->Init())
    {
        std::cerr << "[time_sync] failed to create writer\n";
        return false;
    }
    return true;
}

bool TimeSyncActivity::SetupReaders()
{
    auto add_and_create = [&](const std::string& topic,
                              std::shared_ptr<DdsReader<CSyncSensorFrameData>>& reader,
                              const DdsReader<CSyncSensorFrameData>::CallbackFunc& callback) -> bool
    {
        if (!node().AddTopic(topic, eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
        {
            std::cerr << "[time_sync] failed to add topic " << topic << "\n";
            return false;
        }

        reader = node().CreateReader<CSyncSensorFrameData>(topic, callback, this);
        if (reader == nullptr || !reader->Init())
        {
            std::cerr << "[time_sync] failed to create reader for topic " << topic << "\n";
            return false;
        }
        return true;
    };

    if (!add_and_create(cfg_.camera_subscribe_topic, camera_reader_,
            std::bind(&TimeSyncActivity::OnCameraCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)))
    {
        return false;
    }
    if (!add_and_create(cfg_.lidar_subscribe_topic, lidar_reader_,
            std::bind(&TimeSyncActivity::OnLidarCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)))
    {
        return false;
    }
    if (!add_and_create(cfg_.radar_subscribe_topic, radar_reader_,
            std::bind(&TimeSyncActivity::OnRadarCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)))
    {
        return false;
    }
    if (!add_and_create(cfg_.imu_subscribe_topic, imu_reader_,
            std::bind(&TimeSyncActivity::OnImuCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3)))
    {
        return false;
    }

    return true;
}

void TimeSyncActivity::OnCameraCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    ++recv_count_camera_;
    StoreMessage(SensorKind::Camera, message);
    std::cout << "[time_sync] recv camera count=" << recv_count_camera_
              << " frame=" << message.base_info().unFrameId()
              << " ts=" << message.base_info().lTimeStamp()
              << " cameras=" << message.camera_batch().unCameraCount()
              << " topic=" << info.topic_name << "\n";
}

void TimeSyncActivity::OnLidarCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    ++recv_count_lidar_;
    std::cout << "[time_sync] recv lidar count=" << recv_count_lidar_
              << " frame=" << message.base_info().unFrameId()
              << " ts=" << message.base_info().lTimeStamp()
              << " lidars=" << message.lidar_batch().unLidarCount()
              << " topic=" << info.topic_name << "\n";
    PublishSynchronizedFrameFromLidar(message);
}

void TimeSyncActivity::OnRadarCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    ++recv_count_radar_;
    StoreMessage(SensorKind::Radar, message);
    std::cout << "[time_sync] recv radar count=" << recv_count_radar_
              << " frame=" << message.base_info().unFrameId()
              << " ts=" << message.base_info().lTimeStamp()
              << " radars=" << message.radar_batch().unRadarCount()
              << " topic=" << info.topic_name << "\n";
}

void TimeSyncActivity::OnImuCallback(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    ++recv_count_imu_;
    StoreMessage(SensorKind::Imu, message);
    std::cout << "[time_sync] recv imu count=" << recv_count_imu_
              << " frame=" << message.base_info().unFrameId()
              << " ts=" << message.base_info().lTimeStamp()
              << " imus=" << message.imu_batch().unImuCount()
              << " topic=" << info.topic_name << "\n";
}

void TimeSyncActivity::StoreMessage(SensorKind kind, const CSyncSensorFrameData& message)
{
    std::lock_guard<std::mutex> lock(queue_mutex_);
    TimedMessage entry;
    entry.timestamp_ms = message.base_info().lTimeStamp();
    entry.message = message;
    const uint64_t min_keep_ts = (entry.timestamp_ms > cfg_.sync_window_ms)
        ? (entry.timestamp_ms - cfg_.sync_window_ms)
        : 0;

    switch (kind)
    {
        case SensorKind::Camera:
            camera_queue_.push_back(std::move(entry));
            PruneQueueByTimestamp(&camera_queue_, min_keep_ts);
            PruneQueue(&camera_queue_, cfg_.camera_queue_size);
            break;
        case SensorKind::Lidar:
            lidar_queue_.push_back(std::move(entry));
            PruneQueueByTimestamp(&lidar_queue_, min_keep_ts);
            PruneQueue(&lidar_queue_, cfg_.lidar_queue_size);
            break;
        case SensorKind::Radar:
            radar_queue_.push_back(std::move(entry));
            PruneQueueByTimestamp(&radar_queue_, min_keep_ts);
            PruneQueue(&radar_queue_, cfg_.radar_queue_size);
            break;
        case SensorKind::Imu:
            imu_queue_.push_back(std::move(entry));
            PruneQueueByTimestamp(&imu_queue_, min_keep_ts);
            PruneQueue(&imu_queue_, cfg_.imu_queue_size);
            break;
    }
}

void TimeSyncActivity::PublishSynchronizedFrameFromLidar(const CSyncSensorFrameData& lidar_message)
{
    CSyncSensorFrameData output = lidar_message;
    output.unValidSensorMask(kValidLidarMask);
    output.strSyncPolicy("lidar_trigger_nearest");

    const uint64_t lidar_ts = lidar_message.base_info().lTimeStamp();
    int64_t camera_delta_ms = 0;
    uint64_t camera_frame_id = 0;
    bool has_camera_match = false;

    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (const TimedMessage* camera = FindClosestWithinWindow(camera_queue_, lidar_ts))
        {
            output.camera_batch(camera->message.camera_batch());
            output.unValidSensorMask(output.unValidSensorMask() | kValidCameraMask);
            camera_delta_ms = static_cast<int64_t>(camera->timestamp_ms) - static_cast<int64_t>(lidar_ts);
            camera_frame_id = camera->message.base_info().unFrameId();
            has_camera_match = true;
        }
        else
        {
            output.camera_batch().base_info(output.base_info());
            output.camera_batch().unCameraCount(0);
            output.camera_batch().vecCameraFrames().clear();
        }

        if (const TimedMessage* radar = FindClosestWithinWindow(radar_queue_, lidar_ts))
        {
            output.radar_batch(radar->message.radar_batch());
            output.unValidSensorMask(output.unValidSensorMask() | kValidRadarMask);
        }
        else
        {
            output.radar_batch().base_info(output.base_info());
            output.radar_batch().unRadarCount(0);
            output.radar_batch().vecRadarFrames().clear();
        }

        if (const TimedMessage* imu = FindClosestWithinWindow(imu_queue_, lidar_ts))
        {
            output.imu_batch(imu->message.imu_batch());
            output.unValidSensorMask(output.unValidSensorMask() | kValidImuMask);
        }
        else
        {
            output.imu_batch().base_info(output.base_info());
            output.imu_batch().unImuCount(0);
            output.imu_batch().vecImuFrames().clear();
        }
    }

    if (writer_ != nullptr)
    {
        const int ret = writer_->SendMessage(&output);
        ++publish_count_;
        std::cout << "[time_sync] publish sync frame count=" << publish_count_
                  << " frame=" << output.base_info().unFrameId()
                  << " mask=" << output.unValidSensorMask()
                  << " cameras=" << output.camera_batch().unCameraCount()
                  << " lidars=" << output.lidar_batch().unLidarCount()
                  << " radars=" << output.radar_batch().unRadarCount()
                  << " imus=" << output.imu_batch().unImuCount()
                  << " lidar_ts=" << lidar_ts
                  << " camera_match=" << (has_camera_match ? 1 : 0);
        if (has_camera_match)
        {
            std::cout << " camera_frame=" << camera_frame_id
                      << " camera_lidar_delta_ms=" << camera_delta_ms;
        }
        else
        {
            std::cout << " camera_lidar_delta_ms=NA";
        }
        std::cout
                  << " ret=" << ret << "\n";
    }
}

void TimeSyncActivity::PruneQueue(std::deque<TimedMessage>* queue, uint32_t max_size)
{
    if (queue == nullptr || max_size == 0)
    {
        return;
    }
    while (queue->size() > max_size)
    {
        queue->pop_front();
    }
}

void TimeSyncActivity::PruneQueueByTimestamp(std::deque<TimedMessage>* queue, uint64_t min_timestamp_ms)
{
    if (queue == nullptr)
    {
        return;
    }

    while (!queue->empty() && queue->front().timestamp_ms < min_timestamp_ms)
    {
        queue->pop_front();
    }
}

const TimeSyncActivity::TimedMessage* TimeSyncActivity::FindClosestWithinWindow(const std::deque<TimedMessage>& queue,
                                                                                uint64_t target_ts) const
{
    const TimedMessage* best = nullptr;
    uint64_t best_delta = 0;
    for (const auto& entry : queue)
    {
        const uint64_t delta = (entry.timestamp_ms > target_ts)
            ? (entry.timestamp_ms - target_ts)
            : (target_ts - entry.timestamp_ms);
        if (delta > cfg_.sync_window_ms)
        {
            continue;
        }
        if (best == nullptr || delta < best_delta)
        {
            best = &entry;
            best_delta = delta;
        }
    }
    return best;
}

}  // namespace newsys

int main()
{
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/time_sync.cfg");
    newsys::TimeSyncActivity activity({ "time_sync_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
