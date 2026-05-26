#include "activity/vision_perception/vision_perception_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"
#include "activity/vision_perception/detector_factory.hpp"
#include "activity/vision_perception/tracking/tracker_factory.hpp"

#include <algorithm>
#include <iostream>
#include <unistd.h>

#include "CSyncSensorFrameData.h"
#include "CSyncSensorFrameDataPubSubTypes.h"
#include "NvBufSurface.h"
#include "VisionPerceptionConfig.pb.h"
#include "VisionObjects.h"
#include "VisionObjectsPubSubTypes.h"

namespace newsys
{

namespace
{

constexpr uint8_t kStorageModeInline = 0;
constexpr uint8_t kStorageModeExternalHandle = 1;

}  // namespace

bool VisionPerceptionActivity::OnConfigure()
{
    if (!LoadConfig())
    {
        return false;
    }

    DdsConfig config = dds_cfg_;
    config.node_name = context().name;

    if (node().Init(config) != 0)
    {
        std::cerr << "[vision] failed to init DDS node\n";
        return false;
    }

    if (!SetupDetector())
    {
        std::cerr << "[vision] failed to setup detector\n";
        return false;
    }

    if (!SetupPublisher())
    {
        std::cerr << "[vision] failed to setup publisher\n";
        return false;
    }

    if (!SetupTracker())
    {
        std::cerr << "[vision] failed to setup tracker\n";
        return false;
    }

    return SetupReader();
}
bool VisionPerceptionActivity::OnActivate()
{
    if (writer_ != nullptr)
    {
        const bool matched = writer_->WaitForMatch(5000);
        std::cout << "[vision] writer wait_for_match result=" << matched
                  << " matched_count=" << writer_->matched_count() << "\n";
    }
    return true;
}
void VisionPerceptionActivity::OnDeactivate() {}
void VisionPerceptionActivity::OnShutdown()
{
    reader_.reset();
    writer_.reset();
    detector_.reset();
    tracker_.reset();
}

bool VisionPerceptionActivity::LoadConfig()
{
    newsys::config::VisionPerceptionConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }
    FillDdsConfig(cfg.dds(), &dds_cfg_);
    cfg_.enable_local_buffer = cfg.local_buffer().enable_local_buffer();
    cfg_.registry_socket_path = cfg.local_buffer().registry_socket_path();
    cfg_.camera_batch_subscribe_topic = cfg.topic().camera_batch_subscribe_topic().empty()
        ? "/time_sync/context"
        : cfg.topic().camera_batch_subscribe_topic();
    cfg_.object_publish_topic = cfg.topic().object_publish_topic();
    cfg_.detector_type = cfg.model().detector_type();
    cfg_.model_root = cfg.model().model_root();
    cfg_.model_path = cfg.model().model_path();
    cfg_.batch_size = cfg.model().batch_size();
    cfg_.score_threshold = cfg.model().score_threshold();
    cfg_.num_classes = cfg.model().num_classes();
    cfg_.input_size = cfg.model().input_size();
    tracking_cfg_.enable_tracking = cfg.tracking().enable_tracking();
    tracking_cfg_.tracker_type = cfg.tracking().tracker_type();
    tracking_cfg_.tracker_buffer_size = cfg.tracking().tracker_buffer_size();
    tracking_cfg_.frame_rate = cfg.tracking().frame_rate();
    tracking_cfg_.track_high_thresh = cfg.tracking().track_high_thresh();
    tracking_cfg_.track_low_thresh = cfg.tracking().track_low_thresh();
    tracking_cfg_.match_thresh = cfg.tracking().match_thresh();
    tracking_cfg_.new_track_thresh = cfg.tracking().new_track_thresh();
    tracking_cfg_.class_history_len = cfg.tracking().class_history_len();
    return true;
}

bool VisionPerceptionActivity::SetupDetector()
{
    detector_ = DetectorFactory::Create(cfg_.detector_type);
    if (!detector_)
    {
        std::cerr << "[vision] unsupported detector_type: " << cfg_.detector_type << "\n";
        return false;
    }

    return detector_->Init(cfg_.model_root,
                           cfg_.model_path,
                           cfg_.batch_size,
                           cfg_.score_threshold,
                           cfg_.input_size,
                           cfg_.num_classes);
}

bool VisionPerceptionActivity::SetupPublisher()
{
    if (cfg_.object_publish_topic.empty())
    {
        std::cerr << "[vision] object_publish_topic 不能为空\n";
        return false;
    }

    if (!node().AddTopic(cfg_.object_publish_topic,
            eprosima::fastdds::dds::TypeSupport(new CVisionObjectsPubSubType())))
    {
        std::cerr << "[vision] failed to add topic " << cfg_.object_publish_topic << "\n";
        return false;
    }

    writer_ = node().CreateWriter(cfg_.object_publish_topic);
    if (writer_ == nullptr || !writer_->Init())
    {
        std::cerr << "[vision] failed to create writer\n";
        return false;
    }
    return true;
}

bool VisionPerceptionActivity::SetupTracker()
{
    if (!tracking_cfg_.enable_tracking)
    {
        return true;
    }

    tracker_ = TrackerFactory::Create(tracking_cfg_.tracker_type);
    if (!tracker_)
    {
        std::cerr << "[vision] unsupported tracker_type: " << tracking_cfg_.tracker_type << "\n";
        return false;
    }

    VisionTrackingConfig tracker_cfg;
    tracker_cfg.enable_tracking = tracking_cfg_.enable_tracking;
    tracker_cfg.tracker_type = tracking_cfg_.tracker_type;
    tracker_cfg.tracker_buffer_size = tracking_cfg_.tracker_buffer_size;
    tracker_cfg.frame_rate = tracking_cfg_.frame_rate;
    tracker_cfg.track_high_thresh = tracking_cfg_.track_high_thresh;
    tracker_cfg.track_low_thresh = tracking_cfg_.track_low_thresh;
    tracker_cfg.match_thresh = tracking_cfg_.match_thresh;
    tracker_cfg.new_track_thresh = tracking_cfg_.new_track_thresh;
    tracker_cfg.class_history_len = tracking_cfg_.class_history_len;

    if (!tracker_->Init(tracker_cfg))
    {
        std::cerr << "[vision] tracker init failed\n";
        tracker_.reset();
        return false;
    }

    std::cout << "[vision] tracker enabled type=" << tracking_cfg_.tracker_type
              << " buffer_size=" << tracking_cfg_.tracker_buffer_size
              << " frame_rate=" << tracking_cfg_.frame_rate << "\n";
    return true;
}

bool VisionPerceptionActivity::SetupReader()
{
    if (!node().AddTopic(cfg_.camera_batch_subscribe_topic,
            eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
    {
        std::cerr << "[vision] failed to add topic " << cfg_.camera_batch_subscribe_topic << "\n";
        return false;
    }

    reader_ = node().CreateReader<CSyncSensorFrameData>(
        cfg_.camera_batch_subscribe_topic,
        std::bind(&VisionPerceptionActivity::OnBatchMessage, this,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
        this);
    if (reader_ == nullptr || !reader_->Init())
    {
        std::cerr << "[vision] failed to create reader\n";
        return false;
    }
    return true;
}

int VisionPerceptionActivity::AcquireLocalBufferFd(const std::string& socket_path, const std::string& token) const
{
    const std::string& path = socket_path.empty() ? cfg_.registry_socket_path : socket_path;
    return buffer_registry_client_.AcquireFd(path, token);
}

bool VisionPerceptionActivity::ReleaseLocalBufferToken(const std::string& socket_path, const std::string& token) const
{
    const std::string& path = socket_path.empty() ? cfg_.registry_socket_path : socket_path;
    return buffer_registry_client_.ReleaseToken(path, token);
}

void VisionPerceptionActivity::OnBatchMessage(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    const auto& camera_batch = message.camera_batch();
    std::cout << "[vision] recv batch frame=" << message.base_info().unFrameId()
              << " cameras=" << camera_batch.vecCameraFrames().size()
              << " topic=" << info.topic_name << "\n";

    if (camera_batch.vecCameraFrames().empty())
    {
        return;
    }

    for (const auto& frame_msg : camera_batch.vecCameraFrames())
    {
        ProcessVideoFrame(frame_msg, info);
    }
}

void VisionPerceptionActivity::ProcessVideoFrame(const CSyncCameraFrameData& message, const DdsMessageInfo& info)
{
    const auto& base_info = message.base_info();
    const auto& buffer = message.buffer();
    const uint32_t camera_id = static_cast<uint32_t>(message.ucCameraId());
    const auto it = last_processed_frame_by_camera_.find(camera_id);
    if (it != last_processed_frame_by_camera_.end() && it->second == base_info.unFrameId())
    {
        std::cout << "[vision] skip duplicate camera frame="
                  << base_info.unFrameId()
                  << " camera_id=" << camera_id
                  << " topic=" << info.topic_name << "\n";
        return;
    }

    std::cout << "[vision] recv frame=" << base_info.unFrameId()
              << " storage=" << static_cast<int>(buffer.eStorageMode())
              << " pixel_fmt=" << static_cast<int>(message.ePixelFormat())
              << " bytes=" << buffer.unDataBytes()
              << " topic=" << info.topic_name << "\n";

    if (buffer.eStorageMode() == kStorageModeExternalHandle && cfg_.enable_local_buffer)
    {
        const std::string registry_socket_path = buffer.strRegistrySocketPath().empty()
            ? cfg_.registry_socket_path
            : buffer.strRegistrySocketPath();

        const int received_fd = AcquireLocalBufferFd(registry_socket_path, buffer.strBufferToken());
        if (received_fd < 0)
        {
            std::cerr << "[vision] failed to acquire local buffer by token: "
                      << buffer.strBufferToken() << "\n";
            return;
        }

        const auto release_token = [&]() {
            ReleaseLocalBufferToken(registry_socket_path, buffer.strBufferToken());
        };

        std::cout << "[vision] local buffer acquired fd=" << received_fd
                  << " token=" << buffer.strBufferToken()
                  << " width=" << message.usImageWidth()
                  << " height=" << message.usImageHeight()
                  << " planes=" << static_cast<int>(buffer.ucPlaneCount())
                  << "\n";

        if (detector_)
        {
            VisionFrameContext frame;
            frame.camera_id = message.ucCameraId();
            frame.frame_id = base_info.unFrameId();
            frame.timestamp_ms = base_info.lTimeStamp();
            frame.pixel_format = message.ePixelFormat();
            frame.memory_type = buffer.eMemoryType();
            frame.width = message.usImageWidth();
            frame.height = message.usImageHeight();
            frame.plane_count = buffer.ucPlaneCount();
            frame.plane_strides.assign(buffer.vecPlaneStride().begin(), buffer.vecPlaneStride().end());
            frame.plane_offsets.assign(buffer.vecPlaneOffset().begin(), buffer.vecPlaneOffset().end());
            frame.plane_bytes_used.assign(buffer.vecPlaneBytesUsed().begin(), buffer.vecPlaneBytesUsed().end());
            frame.dmabuf_fd = received_fd;
            frame.surface = nullptr;
            frame.token = buffer.strBufferToken();

            VisionDetections detections;
            if (!detector_->Detect(frame, &detections))
            {
                std::cerr << "[vision] detector run failed\n";
            }
            else
            {
                if (tracking_cfg_.enable_tracking && tracker_)
                {
                    if (!tracker_->Update(frame, &detections))
                    {
                        std::cerr << "[vision] tracker update failed, keep detector output\n";
                    }
                }

                std::cout << "[vision] detector=" << detections.backend_name
                          << " tracking=" << (detections.tracking_enabled ? detections.tracking_backend : "disabled")
                          << " objects=" << detections.object_count << "\n";
                if (!detections.objects.empty())
                {
                    std::cout << "[vision] sample track ids:";
                    const std::size_t count = std::min<std::size_t>(5, detections.objects.size());
                    for (std::size_t i = 0; i < count; ++i)
                    {
                        std::cout << " " << detections.objects[i].track_id;
                    }
                    std::cout << "\n";
                }

                if (writer_ != nullptr)
                {
                    CVisionObjects msg;
                    msg.unFrameId(frame.frame_id);
                    msg.lTimeStamp(frame.timestamp_ms);
                    msg.ucCameraId(static_cast<uint8_t>(frame.camera_id));

                    for (const auto& det : detections.objects)
                    {
                        CVisionObject obj;
                        const float x1 = det.bbox_xyxy[0];
                        const float y1 = det.bbox_xyxy[1];
                        const float x2 = det.bbox_xyxy[2];
                        const float y2 = det.bbox_xyxy[3];
                        obj.trackid(static_cast<int32_t>(det.track_id));
                        obj.classid(static_cast<int32_t>(det.class_id));
                        obj.ucSource(1);
                        obj.label(static_cast<uint8_t>(std::max(0, det.class_id)));
                        obj.x((x1 + x2) * 0.5f);
                        obj.y((y1 + y2) * 0.5f);
                        obj.w(std::max(0.0f, x2 - x1));
                        obj.h(std::max(0.0f, y2 - y1));
                        obj.yaw(0.0f);
                        obj.vx(0.0f);
                        obj.vy(0.0f);
                        obj.confidence(det.score);
                        obj.fusioned_confidence(det.score);
                        msg.vecObjectResult().push_back(obj);
                    }
                    msg.unObjectCount(static_cast<uint32_t>(msg.vecObjectResult().size()));

                    const int ret = writer_->SendMessage(&msg);
                    if (ret != 0)
                    {
                        std::cerr << "[vision] failed to publish VisionObjects ret=" << ret << "\n";
                    }
                }

                last_processed_frame_by_camera_[camera_id] = base_info.unFrameId();
            }
        }
        close(received_fd);
        release_token();
        return;
    }

    if (buffer.eStorageMode() == kStorageModeInline)
    {
        std::cerr << "[vision] inline image is disabled for vision_perception\n";
    }
}

}  // namespace newsys

int main()
{
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/vision_perception.cfg");
    newsys::VisionPerceptionActivity activity({ "vision_perception_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
