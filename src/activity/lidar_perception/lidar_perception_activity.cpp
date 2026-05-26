#include "activity/lidar_perception/lidar_perception_activity.hpp"
#include "activity/common/activity_cli.hpp"
#include "activity/common/proto_config_loader.hpp"
#include "activity/common/shared_buffer_layout.hpp"

#include <algorithm>
#include <iostream>
#include <sys/mman.h>
#include <unistd.h>

#include "CAlgResult.h"
#include "CAlgResultPubSubTypes.h"
#include "CSyncSensorFrameDataPubSubTypes.h"
#include "LidarPerceptionConfig.pb.h"
#include "pointpillar/lidar-postprocess.hpp"

namespace newsys
{

namespace
{

bool UseCenterPointBackend(const std::string& backend, const std::string& model_path)
{
    if (backend == "centerpoint")
    {
        return true;
    }
    return model_path.find("centerpoint") != std::string::npos ||
        model_path.find("rpn_centerhead") != std::string::npos;
}

std::string ClassNameFromId(int id)
{
    switch (id)
    {
        case 0: return "car";
        case 1: return "pedestrian";
        case 2: return "cyclist";
        default: return "unknown";
    }
}

std::string CenterPointClassNameFromId(int id)
{
    switch (id)
    {
        case 0: return "car";
        case 1: return "truck";
        case 2: return "construction_vehicle";
        case 3: return "bus";
        case 4: return "trailer";
        case 5: return "barrier";
        case 6: return "motorcycle";
        case 7: return "bicycle";
        case 8: return "pedestrian";
        case 9: return "traffic_cone";
        default: return "unknown";
    }
}

struct PointStats
{
    float min_x{0.0F};
    float max_x{0.0F};
    float min_y{0.0F};
    float max_y{0.0F};
    float min_z{0.0F};
    float max_z{0.0F};
    float min_i{0.0F};
    float max_i{0.0F};
    bool valid{false};
};

PointStats ComputePointStats(const float* pts, uint32_t point_count, uint32_t dim)
{
    PointStats stats;
    if (pts == nullptr || dim < 4U || point_count == 0U)
    {
        return stats;
    }

    stats.valid = true;
    stats.min_x = stats.max_x = pts[0];
    stats.min_y = stats.max_y = pts[1];
    stats.min_z = stats.max_z = pts[2];
    stats.min_i = stats.max_i = pts[3];

    for (uint32_t i = 0; i < point_count; ++i)
    {
        const std::size_t offset = static_cast<std::size_t>(i) * dim;
        const float x = pts[offset + 0];
        const float y = pts[offset + 1];
        const float z = pts[offset + 2];
        const float intensity = pts[offset + 3];

        stats.min_x = std::min(stats.min_x, x);
        stats.max_x = std::max(stats.max_x, x);
        stats.min_y = std::min(stats.min_y, y);
        stats.max_y = std::max(stats.max_y, y);
        stats.min_z = std::min(stats.min_z, z);
        stats.max_z = std::max(stats.max_z, z);
        stats.min_i = std::min(stats.min_i, intensity);
        stats.max_i = std::max(stats.max_i, intensity);
    }

    return stats;
}

const float* ValidateSharedLidarBuffer(const void* mapped,
                                       const CSyncLidarFrameData& frame,
                                       std::size_t expected_payload_bytes)
{
    if (mapped == nullptr)
    {
        return nullptr;
    }

    const auto* header = static_cast<const SharedBufferHeader*>(mapped);
    const uint64_t seq0 = header->sequence;
    __sync_synchronize();

    const bool valid = header->magic == kSharedBufferMagic &&
        header->version == kSharedBufferVersion &&
        header->buffer_type == kSharedBufferTypeLidarPoints &&
        (seq0 % 2U) == 0U &&
        header->frame_id == frame.base_info().unFrameId() &&
        header->timestamp_ms == frame.base_info().lTimeStamp() &&
        header->point_count == frame.unPointCount() &&
        header->point_dim == frame.ucPointDim() &&
        header->payload_bytes == expected_payload_bytes;

    __sync_synchronize();
    const uint64_t seq1 = header->sequence;
    if (!valid || seq0 != seq1)
    {
        return nullptr;
    }

    return reinterpret_cast<const float*>(header + 1);
}

}  // namespace

bool LidarPerceptionActivity::OnConfigure()
{
    if (!LoadConfig())
    {
        return false;
    }

    DdsConfig config = dds_cfg_;
    config.node_name = context().name;
    if (node().Init(config) != 0)
    {
        std::cerr << "[lidar_perception] failed to init DDS node\n";
        return false;
    }

    if (!SetupPublisher())
    {
        return false;
    }

    if (!SetupGroundFilter())
    {
        return false;
    }

    if (UseCenterPointBackend(cfg_.inference_backend, cfg_.model_path))
    {
        if (!SetupCenterPoint())
        {
            return false;
        }
    }
    else if (!SetupPointPillars())
    {
        return false;
    }

    if (!node().AddTopic(cfg_.lidar_subscribe_topic,
            eprosima::fastdds::dds::TypeSupport(new CSyncSensorFrameDataPubSubType())))
    {
        std::cerr << "[lidar_perception] failed to add topic " << cfg_.lidar_subscribe_topic << "\n";
        return false;
    }

    reader_ = node().CreateReader<CSyncSensorFrameData>(
        cfg_.lidar_subscribe_topic,
        std::bind(&LidarPerceptionActivity::OnSyncMessage, this,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
        this);
    if (reader_ == nullptr || !reader_->Init())
    {
        std::cerr << "[lidar_perception] failed to create reader\n";
        return false;
    }

    return true;
}
bool LidarPerceptionActivity::OnActivate() { return true; }
void LidarPerceptionActivity::OnDeactivate() {}
void LidarPerceptionActivity::OnShutdown()
{
    reader_.reset();
    writer_.reset();
}

bool LidarPerceptionActivity::LoadConfig()
{
    newsys::config::LidarPerceptionConfig cfg;
    if (!LoadTextProtoFile(context().config_path, &cfg))
    {
        return false;
    }
    FillDdsConfig(cfg.dds(), &dds_cfg_);
    cfg_.domain_id = dds_cfg_.domain_id;
    cfg_.comm_type = cfg.dds().comm_type();
    cfg_.segment_size = dds_cfg_.segment_size;
    cfg_.lidar_subscribe_topic = cfg.topic().lidar_subscribe_topic();
    cfg_.object_publish_topic = cfg.topic().object_publish_topic();
    cfg_.enable_local_buffer = cfg.local_buffer().enable_local_buffer();
    cfg_.registry_socket_path = cfg.local_buffer().registry_socket_path();
    cfg_.enable_ground_removal = cfg.ground_filter().enable_ground_removal();
    cfg_.ground_filter_method = cfg.ground_filter().method().empty()
        ? "patchworkpp"
        : cfg.ground_filter().method();
    cfg_.ground_filter_cfg.verbose = cfg.ground_filter().verbose();
    cfg_.ground_filter_cfg.enable_rnr = !cfg.has_ground_filter() || cfg.ground_filter().enable_rnr();
    cfg_.ground_filter_cfg.enable_rvpf = !cfg.has_ground_filter() || cfg.ground_filter().enable_rvpf();
    cfg_.ground_filter_cfg.enable_tgr = !cfg.has_ground_filter() || cfg.ground_filter().enable_tgr();
    cfg_.ground_filter_cfg.num_iter = cfg.ground_filter().num_iter() == 0 ? 3U : cfg.ground_filter().num_iter();
    cfg_.ground_filter_cfg.num_lpr = cfg.ground_filter().num_lpr() == 0 ? 20U : cfg.ground_filter().num_lpr();
    cfg_.ground_filter_cfg.num_min_pts = cfg.ground_filter().num_min_pts() == 0 ? 10U : cfg.ground_filter().num_min_pts();
    cfg_.ground_filter_cfg.sensor_height = cfg.ground_filter().sensor_height() == 0.0F ? 1.723F : cfg.ground_filter().sensor_height();
    cfg_.ground_filter_cfg.th_seeds = cfg.ground_filter().th_seeds() == 0.0F ? 0.125F : cfg.ground_filter().th_seeds();
    cfg_.ground_filter_cfg.th_dist = cfg.ground_filter().th_dist() == 0.0F ? 0.125F : cfg.ground_filter().th_dist();
    cfg_.ground_filter_cfg.max_range = cfg.ground_filter().max_range() == 0.0F ? 80.0F : cfg.ground_filter().max_range();
    cfg_.ground_filter_cfg.min_range = cfg.ground_filter().min_range() == 0.0F ? 2.7F : cfg.ground_filter().min_range();
    cfg_.ground_filter_cfg.uprightness_thr = cfg.ground_filter().uprightness_thr() == 0.0F ? 0.707F : cfg.ground_filter().uprightness_thr();
    cfg_.ground_filter_cfg.adaptive_seed_selection_margin =
        cfg.ground_filter().adaptive_seed_selection_margin() == 0.0F
            ? -1.2F
            : cfg.ground_filter().adaptive_seed_selection_margin();
    cfg_.model_path = cfg.model().model_path();
    if (!cfg_.model_path.empty() && cfg_.model_path.front() != '/')
    {
        cfg_.model_path = newsys::ProjectConfigPath(cfg_.model_path);
    }
    cfg_.score_threshold = cfg.model().score_threshold();
    cfg_.max_points = cfg.model().max_points();
    if (UseCenterPointBackend(cfg_.inference_backend, cfg_.model_path))
    {
        cfg_.inference_backend = "centerpoint";
    }
    return true;
}

bool LidarPerceptionActivity::SetupGroundFilter()
{
    if (!cfg_.enable_ground_removal)
    {
        return true;
    }
    if (cfg_.ground_filter_method != "patchworkpp")
    {
        std::cerr << "[lidar_perception] unsupported ground_filter.method: "
                  << cfg_.ground_filter_method << "\n";
        return false;
    }
    return ground_filter_.Init(cfg_.ground_filter_cfg);
}

int LidarPerceptionActivity::AcquireLocalBufferFd(const std::string& socket_path, const std::string& token) const
{
    const std::string& path = socket_path.empty() ? cfg_.registry_socket_path : socket_path;
    return buffer_registry_client_.AcquireFd(path, token);
}

bool LidarPerceptionActivity::ReleaseLocalBufferToken(const std::string& socket_path, const std::string& token) const
{
    const std::string& path = socket_path.empty() ? cfg_.registry_socket_path : socket_path;
    return buffer_registry_client_.ReleaseToken(path, token);
}

bool LidarPerceptionActivity::SetupPublisher()
{
    if (cfg_.object_publish_topic.empty())
    {
        std::cerr << "[lidar_perception] object_publish_topic 不能为空\n";
        return false;
    }

    if (!node().AddTopic(cfg_.object_publish_topic,
            eprosima::fastdds::dds::TypeSupport(new CAlgResultPubSubType())))
    {
        std::cerr << "[lidar_perception] failed to add topic " << cfg_.object_publish_topic << "\n";
        return false;
    }

    writer_ = node().CreateWriter(cfg_.object_publish_topic);
    if (writer_ == nullptr || !writer_->Init())
    {
        std::cerr << "[lidar_perception] failed to create writer\n";
        return false;
    }
    return true;
}

bool LidarPerceptionActivity::SetupPointPillars()
{
    cfg_.inference_backend = "pointpillars";
    PointPillarsRuntimeConfig runtime_cfg;
    runtime_cfg.model_path = cfg_.model_path;
    runtime_cfg.score_threshold = cfg_.score_threshold;
    runtime_cfg.max_points = cfg_.max_points;
    runtime_cfg.enable_timer = false;
    return pointpillars_.Init(runtime_cfg);
}

bool LidarPerceptionActivity::SetupCenterPoint()
{
    cfg_.inference_backend = "centerpoint";
    CenterPointRuntimeConfig runtime_cfg;
    runtime_cfg.model_path = cfg_.model_path;
    runtime_cfg.score_threshold = cfg_.score_threshold;
    runtime_cfg.max_points = cfg_.max_points;
    runtime_cfg.enable_timer = false;
    return centerpoint_.Init(runtime_cfg);
}

void LidarPerceptionActivity::OnSyncMessage(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void*)
{
    ++recv_count_;
    const auto& batch = message.lidar_batch();
    std::cout << "[lidar_perception] recv_count=" << recv_count_
              << " frame=" << message.base_info().unFrameId()
              << " lidar_count=" << batch.unLidarCount()
              << " topic=" << info.topic_name;

    if (!batch.vecLidarFrames().empty())
    {
        const auto& frame = batch.vecLidarFrames().front();
        const uint32_t point_count = frame.unPointCount();
        const uint32_t point_dim = frame.ucPointDim();
        const std::size_t required_bytes = static_cast<std::size_t>(point_count) * point_dim * sizeof(float);
        const float* points = nullptr;
        void* mapped = nullptr;
        int received_fd = -1;

        if (frame.buffer().eStorageMode() == 0)
        {
            const auto& pts = frame.vecPointsF32();
            if (pts.size() >= static_cast<std::size_t>(point_count) * point_dim)
            {
                points = pts.data();
            }
        }
        else if (frame.buffer().eStorageMode() == 1 && cfg_.enable_local_buffer)
        {
            const std::string registry_socket_path = frame.buffer().strRegistrySocketPath().empty()
                ? cfg_.registry_socket_path
                : frame.buffer().strRegistrySocketPath();
            received_fd = AcquireLocalBufferFd(registry_socket_path, frame.buffer().strBufferToken());
            if (received_fd >= 0)
            {
                mapped = ::mmap(nullptr, sizeof(SharedBufferHeader) + required_bytes, PROT_READ, MAP_SHARED, received_fd, 0);
                if (mapped != MAP_FAILED)
                {
                    points = ValidateSharedLidarBuffer(mapped, frame, required_bytes);
                }
                else
                {
                    mapped = nullptr;
                }
            }
        }

        std::cout << " first_lidar=" << frame.strLidarName()
                  << " points=" << point_count
                  << " point_dim=" << static_cast<int>(point_dim)
                  << " bytes=" << frame.buffer().unDataBytes();

        if (points == nullptr && point_count > 0U)
        {
            std::cerr << " point_buffer_unavailable=1";
        }
        else
        {
            const float* inference_points = points;
            uint32_t inference_point_count = point_count;
            uint32_t inference_point_dim = point_dim;
            if (cfg_.enable_ground_removal)
            {
                if (!ground_filter_.Filter(points,
                                           point_count,
                                           point_dim,
                                           &inference_points,
                                           &inference_point_count,
                                           &inference_point_dim))
                {
                    std::cerr << " ground_filter_failed=1";
                    inference_points = points;
                    inference_point_count = point_count;
                    inference_point_dim = point_dim;
                }
                else
                {
                    const auto& ground_stats = ground_filter_.last_stats();
                    std::cout << " ground_filter={method=" << cfg_.ground_filter_method
                              << ",input=" << ground_stats.input_points
                              << ",nonground=" << ground_stats.nonground_points
                              << ",removed=" << ground_stats.removed_ground_points
                              << "}";
                }
            }

            std::vector<pointpillar::lidar::BoundingBox> boxes;
            if (cfg_.inference_backend == "centerpoint")
            {
                std::vector<CenterPointBox> centerpoint_boxes;
                if (!centerpoint_.Infer(inference_points, inference_point_count, inference_point_dim, &centerpoint_boxes))
                {
                    std::cerr << " infer_failed=1";
                }
                else
                {
                    const PointStats stats = ComputePointStats(inference_points, inference_point_count, inference_point_dim);
                    const auto& filter_stats = centerpoint_.last_filter_stats();
                    std::cout << " backend=centerpoint"
                              << " boxes=" << centerpoint_boxes.size();
                    if (stats.valid)
                    {
                        std::cout << " x=[" << stats.min_x << "," << stats.max_x << "]"
                                  << " y=[" << stats.min_y << "," << stats.max_y << "]"
                                  << " z=[" << stats.min_z << "," << stats.max_z << "]"
                                  << " i=[" << stats.min_i << "," << stats.max_i << "]";
                    }
                    std::cout << " filtered={input=" << filter_stats.input_points
                              << ",valid=" << filter_stats.valid_points
                              << ",nan=" << filter_stats.dropped_nan
                              << ",limit=" << filter_stats.dropped_limit
                              << "}";
                    if (!centerpoint_boxes.empty())
                    {
                        const auto& box0 = centerpoint_boxes.front();
                        std::cout << " first_box={cls=" << box0.class_id
                                  << ",score=" << box0.score
                                  << ",x=" << box0.x
                                  << ",y=" << box0.y
                                  << ",z=" << box0.z
                                  << ",w=" << box0.w
                                  << ",l=" << box0.l
                                  << ",h=" << box0.h
                                  << ",yaw=" << box0.yaw
                                  << "}";
                    }
                    PublishResult(message, centerpoint_boxes);
                }
            }
            else
            {
                if (!pointpillars_.Infer(inference_points, inference_point_count, inference_point_dim, &boxes))
                {
                    std::cerr << " infer_failed=1";
                }
                else
                {
                    const PointStats stats = ComputePointStats(inference_points, inference_point_count, inference_point_dim);
                    const auto& filter_stats = pointpillars_.last_filter_stats();
                    std::cout << " backend=pointpillars"
                              << " boxes=" << boxes.size();
                    if (stats.valid)
                    {
                        std::cout << " x=[" << stats.min_x << "," << stats.max_x << "]"
                                  << " y=[" << stats.min_y << "," << stats.max_y << "]"
                                  << " z=[" << stats.min_z << "," << stats.max_z << "]"
                                  << " i=[" << stats.min_i << "," << stats.max_i << "]";
                    }
                    std::cout << " filtered={input=" << filter_stats.input_points
                              << ",valid=" << filter_stats.valid_points
                              << ",nan=" << filter_stats.dropped_nan
                              << ",range=" << filter_stats.dropped_range
                              << "}";
                    if (!boxes.empty())
                    {
                        const auto& box0 = boxes.front();
                        std::cout << " first_box={cls=" << box0.id
                                  << ",score=" << box0.score
                                  << ",x=" << box0.x
                                  << ",y=" << box0.y
                                  << ",z=" << box0.z
                                  << ",w=" << box0.w
                                  << ",l=" << box0.l
                                  << ",h=" << box0.h
                                  << ",yaw=" << box0.rt
                                  << "}";
                    }
                    PublishResult(message, boxes);
                }
            }
        }

        if (mapped != nullptr)
        {
            ::munmap(mapped, sizeof(SharedBufferHeader) + required_bytes);
        }
        if (received_fd >= 0)
        {
            ReleaseLocalBufferToken(frame.buffer().strRegistrySocketPath(), frame.buffer().strBufferToken());
            ::close(received_fd);
        }
    }

    std::cout << "\n";
}

void LidarPerceptionActivity::PublishResult(const CSyncSensorFrameData& message,
                                            const std::vector<CenterPointBox>& boxes)
{
    if (writer_ == nullptr)
    {
        return;
    }

    CAlgResult result;
    result.eDataType(2);
    result.eDataSourceType(2);
    result.unFrameId(message.base_info().unFrameId());
    result.lTimeStamp(message.base_info().lTimeStamp());
    result.mapTimeStamp()[2] = result.lTimeStamp();

    CFrameResult frame_result;
    frame_result.eDataType(2);
    frame_result.eDataSourceType(2);
    frame_result.unFrameId(result.unFrameId());
    frame_result.lTimeStamp(result.lTimeStamp());
    frame_result.mapTimeStamp()[2] = frame_result.lTimeStamp();

    auto& objects = frame_result.vecObjectResult();
    objects.reserve(boxes.size());
    for (const auto& box : boxes)
    {
        CObjectResult object;
        object.strClass(CenterPointClassNameFromId(box.class_id));
        object.ucSource(2);
        object.x(box.x);
        object.y(box.y);
        object.z(box.z);
        object.w(box.w);
        object.l(box.l);
        object.h(box.h);
        object.yaw(box.yaw);
        object.vx(0.0F);
        object.vy(0.0F);
        object.vz(0.0F);
        object.confidence(box.score);
        object.fusioned_confidence(box.score);
        object.label(static_cast<uint8_t>(std::max(0, box.class_id)));
        object.trackid(-1);
        objects.push_back(std::move(object));
    }

    result.vecFrameResult().push_back(std::move(frame_result));
    const int ret = writer_->SendMessage(&result);
    if (ret != 0)
    {
        std::cerr << "[lidar_perception] failed to publish CAlgResult ret=" << ret << "\n";
    }
}

void LidarPerceptionActivity::PublishResult(const CSyncSensorFrameData& message,
                                            const std::vector<pointpillar::lidar::BoundingBox>& boxes)
{
    if (writer_ == nullptr)
    {
        return;
    }

    CAlgResult result;
    result.eDataType(2);
    result.eDataSourceType(2);
    result.unFrameId(message.base_info().unFrameId());
    result.lTimeStamp(message.base_info().lTimeStamp());
    result.mapTimeStamp()[2] = result.lTimeStamp();

    CFrameResult frame_result;
    frame_result.eDataType(2);
    frame_result.eDataSourceType(2);
    frame_result.unFrameId(result.unFrameId());
    frame_result.lTimeStamp(result.lTimeStamp());
    frame_result.mapTimeStamp()[2] = frame_result.lTimeStamp();

    auto& objects = frame_result.vecObjectResult();
    objects.reserve(boxes.size());
    for (const auto& box : boxes)
    {
        CObjectResult object;
        object.strClass(ClassNameFromId(box.id));
        object.ucSource(2);
        object.x(box.x);
        object.y(box.y);
        object.z(box.z);
        object.w(box.w);
        object.l(box.l);
        object.h(box.h);
        object.yaw(box.rt);
        object.vx(0.0F);
        object.vy(0.0F);
        object.vz(0.0F);
        object.confidence(box.score);
        object.fusioned_confidence(box.score);
        object.label(static_cast<uint8_t>(std::max(0, box.id)));
        object.trackid(-1);
        objects.push_back(std::move(object));
    }

    result.vecFrameResult().push_back(std::move(frame_result));
    const int ret = writer_->SendMessage(&result);
    if (ret != 0)
    {
        std::cerr << "[lidar_perception] failed to publish CAlgResult ret=" << ret << "\n";
    }
}

}  // namespace newsys

int main()
{
    const std::string config_path = newsys::ProjectConfigPath("conf/activity/lidar_perception.cfg");
    newsys::LidarPerceptionActivity activity({ "lidar_perception_activity", config_path });
    if (!activity.Configure()) return 1;
    if (!activity.Activate()) return 2;
    newsys::WaitForShutdownSignal();
    activity.Deactivate();
    activity.Shutdown();
    return 0;
}
