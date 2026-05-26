#include "activity/sensor_hub/sensor_hub_activity.hpp"

#include <chrono>
#include <cstdlib>
#include <functional>
#include <iostream>

#include "CSyncSensorFrameData.h"
#include "CSyncSensorFrameDataPubSubTypes.h"
#include "SensorHubConfig.pb.h"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"

namespace newsys
{

namespace
{

constexpr uint8_t kLegacyDataTypeCamera = 1;
constexpr uint8_t kSyncValidCameraMask = 1U << 0;
constexpr uint8_t kSyncValidLidarMask = 1U << 1;

}  // namespace

bool SensorHubActivity::OnConfigure()
{
    if (!LoadConfig())
    {
        std::cerr << "[sensor_hub] failed to load config from " << context().config_path << "\n";
        return false;
    }

    if (!SetupPublisher())
    {
        return false;
    }

    return true;
}

bool SensorHubActivity::OnActivate()
{
    running_.store(true);

    if (sync_camera_writer_ != nullptr)
    {
        const bool matched = sync_camera_writer_->WaitForMatch(5000);
        std::cout << "[sensor_hub] sync camera writer wait_for_match result=" << matched
                  << " matched_count=" << sync_camera_writer_->matched_count()
                  << " topic=" << camera_sync_topic_ << "\n";
    }
    if (sync_lidar_writer_ != nullptr)
    {
        const bool matched = sync_lidar_writer_->WaitForMatch(5000);
        std::cout << "[sensor_hub] sync lidar writer wait_for_match result=" << matched
                  << " matched_count=" << sync_lidar_writer_->matched_count()
                  << " topic=" << lidar_sync_topic_ << "\n";
    }

    if (!camera_cfgs_.empty() && !StartCameraSources())
    {
        StopLidarSource();
        StopCameraSources();
        return false;
    }

    if (lidar_cfg_.enabled && !StartLidarSource())
    {
        StopLidarSource();
        StopCameraSources();
        return false;
    }

    if (!camera_cfgs_.empty() && !StartAggregateThread())
    {
        StopLidarSource();
        StopCameraSources();
        return false;
    }

    return true;
}

void SensorHubActivity::OnDeactivate()
{
    running_.store(false);
    aggregate_running_.store(false);
    aggregate_cv_.notify_all();

    StopAggregateThread();
    StopLidarSource();
    StopCameraSources();

    sync_camera_writer_.reset();
    sync_lidar_writer_.reset();
}

void SensorHubActivity::OnShutdown()
{
    OnDeactivate();
}

bool SensorHubActivity::LoadConfig()
{
    newsys::config::SensorHubConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }

    FillDdsConfig(cfg.dds(), &dds_cfg_);
    camera_cfgs_.clear();
    camera_sources_.clear();
    lidar_source_.reset();

    camera_sync_topic_ = !cfg.topic().camera_sync_publish_topic().empty()
        ? cfg.topic().camera_sync_publish_topic()
        : "/sensor_hub/camera/sync_frame";
    lidar_sync_topic_ = !cfg.topic().lidar_sync_publish_topic().empty()
        ? cfg.topic().lidar_sync_publish_topic()
        : "/sensor_hub/lidar/sync_frame";

    lidar_cfg_.enabled = cfg.has_lidar() && cfg.lidar().enabled();
    lidar_cfg_.publish_topic = cfg.has_lidar() && !cfg.lidar().publish_topic().empty()
        ? cfg.lidar().publish_topic()
        : cfg.topic().lidar_publish_topic();
    lidar_cfg_.lidar_type = cfg.has_lidar() && !cfg.lidar().lidar_type().empty()
        ? cfg.lidar().lidar_type()
        : "RSAIRY";
    lidar_cfg_.host_address = cfg.has_lidar() && !cfg.lidar().host_address().empty()
        ? cfg.lidar().host_address()
        : "0.0.0.0";
    lidar_cfg_.sensor_address = cfg.has_lidar() ? cfg.lidar().sensor_address() : "";
    lidar_cfg_.msop_port = cfg.has_lidar() ? static_cast<uint16_t>(cfg.lidar().msop_port()) : 6699;
    lidar_cfg_.difop_port = cfg.has_lidar() ? static_cast<uint16_t>(cfg.lidar().difop_port()) : 7788;
    lidar_cfg_.imu_port = cfg.has_lidar() ? static_cast<uint16_t>(cfg.lidar().imu_port()) : 0;
    lidar_cfg_.socket_recv_buf = cfg.has_lidar() ? cfg.lidar().socket_recv_buf() : (4U * 1024U * 1024U);
    lidar_cfg_.use_lidar_clock = cfg.has_lidar() && cfg.lidar().use_lidar_clock();
    lidar_cfg_.dense_points = cfg.has_lidar() && cfg.lidar().dense_points();
    lidar_cfg_.ts_first_point = cfg.has_lidar() && cfg.lidar().ts_first_point();
    lidar_cfg_.wait_for_difop = !cfg.has_lidar() || cfg.lidar().wait_for_difop();
    lidar_cfg_.min_distance = cfg.has_lidar() ? cfg.lidar().min_distance() : 0.2F;
    lidar_cfg_.max_distance = cfg.has_lidar() ? cfg.lidar().max_distance() : 200.0F;
    lidar_cfg_.start_angle = cfg.has_lidar() ? cfg.lidar().start_angle() : 0.0F;
    lidar_cfg_.end_angle = cfg.has_lidar() ? cfg.lidar().end_angle() : 360.0F;
    lidar_cfg_.split_angle = cfg.has_lidar() ? cfg.lidar().split_angle() : 0.0F;
    lidar_cfg_.frame_id = cfg.has_lidar() && !cfg.lidar().frame_id().empty()
        ? cfg.lidar().frame_id()
        : "rslidar";
    lidar_cfg_.enable_registry = !cfg.has_lidar() || cfg.lidar().enable_registry();
    lidar_cfg_.registry_socket_path = cfg.has_lidar() && !cfg.lidar().registry_socket_path().empty()
        ? cfg.lidar().registry_socket_path()
        : "/tmp/new_system_buffer_registry_lidar.sock";
    lidar_cfg_.token_prefix = cfg.has_lidar() && !cfg.lidar().token_prefix().empty()
        ? cfg.lidar().token_prefix()
        : "lidar";
    lidar_cfg_.shared_buffer_count = cfg.has_lidar() && cfg.lidar().shared_buffer_count() != 0
        ? cfg.lidar().shared_buffer_count()
        : 4U;

    auto append_camera_cfg = [&](SensorHubCameraConfig camera_cfg) {
        camera_cfg.publish_topic = camera_sync_topic_;
        camera_cfgs_.push_back(std::move(camera_cfg));
    };

    if (cfg.cameras_size() > 0)
    {
        for (const auto& camera_node : cfg.cameras())
        {
            SensorHubCameraConfig camera_cfg;
            camera_cfg.pixel_format = camera_node.pixel_format().empty() ? "UYVY" : camera_node.pixel_format();
            camera_cfg.camera_type = camera_node.camera_type();
            camera_cfg.camera_name = camera_node.camera_name();
            camera_cfg.device = camera_node.device();
            camera_cfg.camera_id = camera_node.camera_id();
            camera_cfg.width = camera_node.width();
            camera_cfg.height = camera_node.height();
            camera_cfg.buffer_count = camera_node.buffer_count() == 0 ? 4 : camera_node.buffer_count();
            camera_cfg.enable_v4l2_config = camera_node.enable_v4l2_config();
            camera_cfg.enable_trigger_config = camera_node.enable_trigger_config();
            camera_cfg.sensor_mode = camera_node.sensor_mode();
            camera_cfg.trig_mode = camera_node.trig_mode();
            camera_cfg.trig_pin = camera_node.trig_pin();
            camera_cfg.bypass_mode = camera_node.bypass_mode();
            camera_cfg.io_mode = camera_node.io_mode();
            camera_cfg.enable_registry = camera_node.enable_registry();
            camera_cfg.registry_socket_path = camera_node.registry_socket_path().empty()
                ? "/tmp/new_system_buffer_registry_camera" + std::to_string(camera_node.camera_id()) + ".sock"
                : camera_node.registry_socket_path();
            camera_cfg.token_prefix = camera_node.token_prefix().empty()
                ? "camera" + std::to_string(camera_node.camera_id())
                : camera_node.token_prefix();
            camera_cfg.sample_timeout_ms = camera_node.sample_timeout_ms() == 0
                ? cfg.local_buffer().sample_timeout_ms()
                : camera_node.sample_timeout_ms();
            if (camera_cfg.sample_timeout_ms == 0)
            {
                camera_cfg.sample_timeout_ms = 100;
            }
            append_camera_cfg(std::move(camera_cfg));
        }
    }
    else if (!cfg.camera().device().empty())
    {
        SensorHubCameraConfig camera_cfg;
        camera_cfg.pixel_format = cfg.camera().pixel_format().empty() ? "UYVY" : cfg.camera().pixel_format();
        camera_cfg.camera_type = cfg.camera().camera_type();
        camera_cfg.camera_name = cfg.camera().camera_name();
        camera_cfg.device = cfg.camera().device();
        camera_cfg.camera_id = cfg.camera().camera_id();
        camera_cfg.width = cfg.camera().width();
        camera_cfg.height = cfg.camera().height();
        camera_cfg.buffer_count = cfg.camera().buffer_count() == 0 ? 4 : cfg.camera().buffer_count();
        camera_cfg.enable_v4l2_config = cfg.v4l2().enable_v4l2_config();
        camera_cfg.enable_trigger_config = cfg.v4l2().enable_trigger_config();
        camera_cfg.sensor_mode = cfg.v4l2().sensor_mode();
        camera_cfg.trig_mode = cfg.v4l2().trig_mode();
        camera_cfg.trig_pin = cfg.v4l2().trig_pin();
        camera_cfg.bypass_mode = cfg.v4l2().bypass_mode();
        camera_cfg.io_mode = cfg.v4l2().io_mode();
        camera_cfg.sample_timeout_ms = cfg.local_buffer().sample_timeout_ms() == 0
            ? 100
            : cfg.local_buffer().sample_timeout_ms();
        camera_cfg.enable_registry = cfg.local_buffer().enable_registry();
        camera_cfg.registry_socket_path = cfg.local_buffer().registry_socket_path().empty()
            ? "/tmp/new_system_buffer_registry_camera" + std::to_string(camera_cfg.camera_id) + ".sock"
            : cfg.local_buffer().registry_socket_path();
        camera_cfg.token_prefix = cfg.local_buffer().token_prefix();
        append_camera_cfg(std::move(camera_cfg));
    }

    return ValidateConfig();
}

bool SensorHubActivity::ValidateConfig() const
{
    if (camera_cfgs_.empty() && !lidar_cfg_.enabled)
    {
        std::cerr << "[sensor_hub] 至少需要一个相机配置或启用一套雷达配置\n";
        return false;
    }

    for (const auto& camera_cfg : camera_cfgs_)
    {
        if (!ValidateCameraConfig(camera_cfg))
        {
            return false;
        }
    }
    if (lidar_cfg_.enabled && !ValidateLidarConfig(lidar_cfg_))
    {
        return false;
    }
    return true;
}

bool SensorHubActivity::ValidateCameraConfig(const SensorHubCameraConfig& camera_cfg) const
{
    if (camera_cfg.device.empty())
    {
        std::cerr << "[sensor_hub] device 不能为空\n";
        return false;
    }
    if (camera_cfg.width == 0 || camera_cfg.height == 0)
    {
        std::cerr << "[sensor_hub] width/height 必须大于 0\n";
        return false;
    }
    if (camera_cfg.enable_v4l2_config)
    {
        if (camera_cfg.sensor_mode == 0)
        {
            std::cerr << "[sensor_hub] enable_v4l2_config=true 时 sensor_mode 必须配置\n";
            return false;
        }
        if (camera_cfg.enable_trigger_config && camera_cfg.trig_pin.empty())
        {
            std::cerr << "[sensor_hub] enable_trigger_config=true 时 trig_pin 不能为空\n";
            return false;
        }
    }
    if (camera_cfg.buffer_count == 0)
    {
        std::cerr << "[sensor_hub] jetson_dmabuf 模式下 buffer_count 必须大于 0\n";
        return false;
    }
    return true;
}

bool SensorHubActivity::ValidateLidarConfig(const SensorHubLidarConfig& lidar_cfg) const
{
    if (lidar_cfg.lidar_type.empty())
    {
        std::cerr << "[sensor_hub] lidar_type 不能为空\n";
        return false;
    }
    if (lidar_cfg.host_address.empty())
    {
        std::cerr << "[sensor_hub] lidar host_address 不能为空\n";
        return false;
    }
    if (lidar_cfg.msop_port == 0 || lidar_cfg.difop_port == 0)
    {
        std::cerr << "[sensor_hub] lidar msop_port / difop_port 必须大于 0\n";
        return false;
    }
    if (lidar_cfg.enable_registry && lidar_cfg.token_prefix.empty())
    {
        std::cerr << "[sensor_hub] lidar enable_registry=true 时 token_prefix 不能为空\n";
        return false;
    }
    if (lidar_cfg.enable_registry && lidar_cfg.shared_buffer_count == 0)
    {
        std::cerr << "[sensor_hub] lidar enable_registry=true 时 shared_buffer_count 必须大于 0\n";
        return false;
    }
    return true;
}

bool SensorHubActivity::SetupPublisher()
{
    DdsConfig config = dds_cfg_;
    config.node_name = context().name;
    if (node().Init(config) != 0)
    {
        std::cerr << "[sensor_hub] failed to init DDS node\n";
        return false;
    }

    if (!camera_cfgs_.empty())
    {
        if (!node().AddTopic(camera_sync_topic_,
                eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
        {
            std::cerr << "[sensor_hub] failed to add sync camera topic " << camera_sync_topic_ << "\n";
            return false;
        }

        sync_camera_writer_ = node().CreateWriter(camera_sync_topic_);
        if (sync_camera_writer_ == nullptr || !sync_camera_writer_->Init())
        {
            std::cerr << "[sensor_hub] failed to create sync camera writer\n";
            return false;
        }
    }

    if (lidar_cfg_.enabled)
    {
        if (!node().AddTopic(lidar_sync_topic_,
                eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
        {
            std::cerr << "[sensor_hub] failed to add sync lidar topic " << lidar_sync_topic_ << "\n";
            return false;
        }

        sync_lidar_writer_ = node().CreateWriter(lidar_sync_topic_);
        if (sync_lidar_writer_ == nullptr || !sync_lidar_writer_->Init())
        {
            std::cerr << "[sensor_hub] failed to create sync lidar writer\n";
            return false;
        }
    }

    return true;
}

bool SensorHubActivity::StartCameraSources()
{
    camera_sources_.clear();
    for (const auto& camera_cfg : camera_cfgs_)
    {
        auto source = std::make_unique<CameraSource>(camera_cfg);
        if (!source->Start(std::bind(&SensorHubActivity::OnCameraFrame, this, std::placeholders::_1)))
        {
            std::cerr << "[sensor_hub] failed to start camera source id=" << camera_cfg.camera_id
                      << " backend=jetson_dmabuf\n";
            StopCameraSources();
            return false;
        }

        std::cout << "[sensor_hub] started camera source camera_id=" << camera_cfg.camera_id
                  << " topic=" << camera_cfg.publish_topic << "\n";
        camera_sources_.push_back(std::move(source));
    }
    return true;
}

void SensorHubActivity::StopCameraSources()
{
    for (auto& source : camera_sources_)
    {
        if (source)
        {
            source->Stop();
        }
    }
    camera_sources_.clear();
}

bool SensorHubActivity::StartLidarSource()
{
    if (!lidar_cfg_.enabled)
    {
        return true;
    }

    lidar_source_ = std::make_unique<RsLidarSource>(lidar_cfg_);
    if (!lidar_source_->Start(std::bind(&SensorHubActivity::PublishLidarFrame, this, std::placeholders::_1)))
    {
        std::cerr << "[sensor_hub] failed to start lidar source\n";
        lidar_source_.reset();
        return false;
    }
    return true;
}

void SensorHubActivity::StopLidarSource()
{
    if (lidar_source_)
    {
        lidar_source_->Stop();
        lidar_source_.reset();
    }
}

bool SensorHubActivity::StartAggregateThread()
{
    aggregate_running_.store(true);
    aggregate_thread_ = std::thread(&SensorHubActivity::AggregateThreadFunc, this);
    return true;
}

void SensorHubActivity::StopAggregateThread()
{
    aggregate_running_.store(false);
    aggregate_cv_.notify_all();
    if (aggregate_thread_.joinable())
    {
        aggregate_thread_.join();
    }
}

void SensorHubActivity::AggregateThreadFunc()
{
    uint64_t sync_frame_id = 0;
    while (aggregate_running_.load())
    {
        uint64_t target_seq = 0;
        {
            std::unique_lock<std::mutex> lock(aggregate_mutex_);
            aggregate_cv_.wait_for(lock, std::chrono::milliseconds(50), [&]() {
                return !aggregate_running_.load() || aggregate_seq_.load() > published_seq_.load();
            });
            if (!aggregate_running_.load())
            {
                break;
            }
            target_seq = aggregate_seq_.load();
            if (target_seq <= published_seq_.load())
            {
                continue;
            }
        }

        CSyncSensorFrameData sync_msg;
        sync_msg.base_info().eDataType(kLegacyDataTypeCamera);
        sync_msg.base_info().eDataSourceType(kLegacyDataTypeCamera);
        sync_msg.base_info().unFrameId(sync_frame_id++);
        sync_msg.base_info().lTimeStamp(NowMs());
        sync_msg.base_info().mapTimeStamp()[kLegacyDataTypeCamera] = sync_msg.base_info().lTimeStamp();
        uint32_t camera_count = 0;
        std::vector<CSyncCameraFrameData> sync_frames;
        sync_frames.reserve(camera_sources_.size());
        for (const auto& source : camera_sources_)
        {
            if (!source)
            {
                continue;
            }

            CSyncCameraFrameData frame;
            if (!source->GetLatestFrame(&frame))
            {
                continue;
            }

            sync_frames.push_back(std::move(frame));
            ++camera_count;
        }

        if (camera_count == 0)
        {
            continue;
        }

        sync_msg.base_info().mapDelay().clear();
        sync_msg.base_info().mapFps().clear();
        sync_msg.unValidSensorMask(kSyncValidCameraMask);
        sync_msg.strSyncPolicy("sensor_hub_camera_batch");
        sync_msg.camera_batch().base_info(sync_msg.base_info());
        sync_msg.camera_batch().unCameraCount(camera_count);
        sync_msg.camera_batch().vecCameraFrames(std::move(sync_frames));
        sync_msg.lidar_batch().base_info(sync_msg.base_info());
        sync_msg.lidar_batch().unLidarCount(0);
        sync_msg.radar_batch().base_info(sync_msg.base_info());
        sync_msg.radar_batch().unRadarCount(0);
        sync_msg.imu_batch().base_info(sync_msg.base_info());
        sync_msg.imu_batch().unImuCount(0);

        const int sync_ret = sync_camera_writer_ != nullptr ? sync_camera_writer_->SendMessage(&sync_msg) : -1;
        std::cout << "[sensor_hub] publish sync camera frame=" << sync_msg.base_info().unFrameId()
                  << " cameras=" << sync_msg.camera_batch().unCameraCount()
                  << " ret=" << sync_ret << "\n";

        published_seq_.store(target_seq);
    }
}

void SensorHubActivity::PublishLidarFrame(const CSyncLidarFrameData& frame)
{
    if (sync_lidar_writer_ == nullptr)
    {
        return;
    }

    CSyncSensorFrameData sync_msg;
    sync_msg.base_info(frame.base_info());
    sync_msg.unValidSensorMask(kSyncValidLidarMask);
    sync_msg.strSyncPolicy("sensor_hub_lidar_frame");
    sync_msg.camera_batch().base_info(sync_msg.base_info());
    sync_msg.camera_batch().unCameraCount(0);
    sync_msg.radar_batch().base_info(sync_msg.base_info());
    sync_msg.radar_batch().unRadarCount(0);
    sync_msg.imu_batch().base_info(sync_msg.base_info());
    sync_msg.imu_batch().unImuCount(0);
    sync_msg.lidar_batch().base_info(sync_msg.base_info());
    sync_msg.lidar_batch().unLidarCount(1);
    sync_msg.lidar_batch().vecLidarFrames().push_back(frame);

    const int sync_ret = sync_lidar_writer_ != nullptr ? sync_lidar_writer_->SendMessage(&sync_msg) : -1;
    std::cout << "[sensor_hub] publish sync lidar frame=" << sync_msg.base_info().unFrameId()
              << " lidars=" << sync_msg.lidar_batch().unLidarCount()
              << " ret=" << sync_ret << "\n";
}

void SensorHubActivity::OnCameraFrame(const CSyncCameraFrameData&)
{
    aggregate_seq_.fetch_add(1);
    aggregate_cv_.notify_one();
}

uint64_t SensorHubActivity::NowMs() const
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}

}  // namespace newsys

int main()
{
    const char* override_config = std::getenv("NEW_SYSTEM_SENSOR_HUB_CONFIG");
    const std::string config_path = (override_config != nullptr && override_config[0] != '\0')
        ? std::string(override_config)
        : newsys::ProjectConfigPath("conf/activity/sensor_hub.cfg");
    newsys::SensorHubActivity activity({ "sensor_hub_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
