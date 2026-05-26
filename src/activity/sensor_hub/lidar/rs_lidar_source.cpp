#include "activity/sensor_hub/lidar/rs_lidar_source.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <sys/mman.h>
#include <unistd.h>

#include "activity/common/shared_buffer_layout.hpp"

namespace newsys
{

namespace
{

constexpr uint8_t kStorageModeInline = 0;
constexpr uint8_t kStorageModeExternalHandle = 1;
constexpr uint8_t kMemoryTypeCpu = 0;
constexpr uint8_t kMemoryTypeCpuSharedFd = 2;

}  // namespace

RsLidarSource::RsLidarSource(const SensorHubLidarConfig& cfg)
    : cfg_(cfg)
{
}

RsLidarSource::~RsLidarSource()
{
    Stop();
}

bool RsLidarSource::Start(const LidarFrameCallback& callback)
{
    frame_callback_ = callback;
    running_.store(true);
    frame_id_.store(0);
    shared_buffer_slots_.clear();
    driver_ = std::make_unique<RsDriver>();

    robosense::lidar::RSDriverParam param;
    param.input_type = robosense::lidar::InputType::ONLINE_LIDAR;
    param.lidar_type = robosense::lidar::strToLidarType(cfg_.lidar_type);
    param.frame_id = cfg_.frame_id;
    param.input_param.host_address = cfg_.host_address;
    param.input_param.msop_port = cfg_.msop_port;
    param.input_param.difop_port = cfg_.difop_port;
    param.input_param.imu_port = cfg_.imu_port;
    param.input_param.socket_recv_buf = cfg_.socket_recv_buf;
    param.decoder_param.use_lidar_clock = cfg_.use_lidar_clock;
    param.decoder_param.dense_points = cfg_.dense_points;
    param.decoder_param.ts_first_point = cfg_.ts_first_point;
    param.decoder_param.wait_for_difop = cfg_.wait_for_difop;
    param.decoder_param.min_distance = cfg_.min_distance;
    param.decoder_param.max_distance = cfg_.max_distance;
    param.decoder_param.start_angle = cfg_.start_angle;
    param.decoder_param.end_angle = cfg_.end_angle;
    param.decoder_param.split_angle = cfg_.split_angle;

    driver_->regPointCloudCallback(
        std::bind(&RsLidarSource::AcquireCloudBuffer, this),
        std::bind(&RsLidarSource::OnPointCloud, this, std::placeholders::_1));
    driver_->regExceptionCallback(
        std::bind(&RsLidarSource::OnException, this, std::placeholders::_1));

    if (cfg_.enable_registry)
    {
        shared_buffer_slots_.resize(cfg_.shared_buffer_count);
        for (std::size_t i = 0; i < shared_buffer_slots_.size(); ++i)
        {
            shared_buffer_slots_[i].token = cfg_.token_prefix + "_buffer" + std::to_string(i);
        }
        if (!buffer_registry_server_.Start(cfg_.registry_socket_path))
        {
            std::cerr << "[sensor_hub][lidar] failed to start local buffer registry server\n";
            Stop();
            return false;
        }
    }

    if (!driver_->init(param))
    {
        std::cerr << "[sensor_hub][lidar] failed to init rs_driver\n";
        Stop();
        return false;
    }

    process_thread_ = std::thread(&RsLidarSource::ProcessThreadFunc, this);

    if (!driver_->start())
    {
        std::cerr << "[sensor_hub][lidar] failed to start rs_driver\n";
        Stop();
        return false;
    }

    std::cout << "[sensor_hub][lidar] started runtime type=" << cfg_.lidar_type
              << " host=" << cfg_.host_address
              << " sensor=" << cfg_.sensor_address
              << " msop=" << cfg_.msop_port
              << " difop=" << cfg_.difop_port << "\n";
    return true;
}

void RsLidarSource::FillSyncLidarFrame(CSyncLidarFrameData* dst,
                                       const std::shared_ptr<LidarPointCloud>& cloud,
                                       uint32_t frame_id)
{
    if (dst == nullptr || !cloud)
    {
        return;
    }

    dst->base_info().eDataType(2);
    dst->base_info().eDataSourceType(2);
    dst->base_info().unFrameId(frame_id);
    dst->base_info().lTimeStamp(static_cast<uint64_t>(cloud->timestamp * 1000.0));
    dst->base_info().mapTimeStamp()[2] = dst->base_info().lTimeStamp();
    dst->strLidarName(cfg_.frame_id.empty() ? "rslidar" : cfg_.frame_id);
    dst->strLidarFrameId(cloud->frame_id.empty() ? cfg_.frame_id : cloud->frame_id);
    dst->strLidarType(cfg_.lidar_type);
    dst->strSensorIp(cfg_.sensor_address);
    dst->strHostIp(cfg_.host_address);
    dst->ucPointDim(5);
    dst->ucHasRing(1);
    dst->ucHasTimestamp(1);
    dst->ucReserved(0);
    dst->unPointCount(static_cast<uint32_t>(cloud->points.size()));
    dst->unPointStrideBytes(static_cast<uint32_t>(sizeof(LidarPointType)));

    const std::size_t packed_float_count = cloud->points.size() * 5U;
    const std::size_t packed_bytes = packed_float_count * sizeof(float);

    dst->buffer().eStorageMode(kStorageModeInline);
    dst->buffer().eMemoryType(kMemoryTypeCpu);
    dst->buffer().ucPlaneCount(0);
    dst->buffer().ucReserved(0);
    dst->buffer().unDataBytes(static_cast<uint32_t>(packed_bytes));
    dst->buffer().vecPlaneStride().clear();
    dst->buffer().vecPlaneOffset().clear();
    dst->buffer().vecPlaneBytesUsed().clear();
    dst->buffer().lBufferHandle(-1);
    dst->buffer().strBufferToken("");
    dst->buffer().strRegistrySocketPath("");

    std::vector<CSyncFieldDescriptor> fields(5);
    fields[0].name("x");
    fields[0].offset_bytes(0);
    fields[0].datatype(1);
    fields[0].count(1);
    fields[1].name("y");
    fields[1].offset_bytes(4);
    fields[1].datatype(1);
    fields[1].count(1);
    fields[2].name("z");
    fields[2].offset_bytes(8);
    fields[2].datatype(1);
    fields[2].count(1);
    fields[3].name("intensity");
    fields[3].offset_bytes(12);
    fields[3].datatype(1);
    fields[3].count(1);
    fields[4].name("ring");
    fields[4].offset_bytes(16);
    fields[4].datatype(1);
    fields[4].count(1);
    dst->vecFields(std::move(fields));

    float* packed_ptr = nullptr;
    if (cfg_.enable_registry && !shared_buffer_slots_.empty())
    {
        const std::size_t preferred_slot = frame_id % shared_buffer_slots_.size();
        std::size_t slot_index = shared_buffer_slots_.size();
        for (std::size_t i = 0; i < shared_buffer_slots_.size(); ++i)
        {
            const std::size_t candidate = (preferred_slot + i) % shared_buffer_slots_.size();
            if (!buffer_registry_server_.IsTokenInUse(shared_buffer_slots_[candidate].token))
            {
                slot_index = candidate;
                break;
            }
        }

        if (slot_index < shared_buffer_slots_.size() && EnsureSharedBufferSlot(slot_index, packed_bytes))
        {
            auto& slot = shared_buffer_slots_[slot_index];
            auto* header = static_cast<SharedBufferHeader*>(slot.mapped);
            uint64_t sequence = slot.sequence_counter + 1U;
            if ((sequence & 1U) == 0U)
            {
                ++sequence;
            }
            header->magic = kSharedBufferMagic;
            header->version = kSharedBufferVersion;
            header->buffer_type = kSharedBufferTypeLidarPoints;
            header->sequence = sequence;
            header->frame_id = frame_id;
            header->timestamp_ms = dst->base_info().lTimeStamp();
            header->point_count = dst->unPointCount();
            header->point_dim = dst->ucPointDim();
            header->payload_bytes = static_cast<uint32_t>(packed_bytes);
            __sync_synchronize();
            packed_ptr = reinterpret_cast<float*>(header + 1);
            dst->buffer().eStorageMode(kStorageModeExternalHandle);
            dst->buffer().eMemoryType(kMemoryTypeCpuSharedFd);
            dst->buffer().lBufferHandle(slot.fd);
            dst->buffer().strBufferToken(slot.token);
            dst->buffer().strRegistrySocketPath(cfg_.registry_socket_path);
            dst->vecPointsF32().clear();
        }
        else
        {
            std::cerr << "[sensor_hub][lidar] all shared buffer slots busy, fallback to inline frame="
                      << frame_id
                      << " points=" << cloud->points.size()
                      << "\n";
        }
    }

    if (packed_ptr == nullptr)
    {
        auto& packed_points = dst->vecPointsF32();
        packed_points.clear();
        packed_points.resize(packed_float_count);
        packed_ptr = packed_points.data();
    }

    std::size_t offset = 0;
    for (const auto& point : cloud->points)
    {
        packed_ptr[offset++] = point.x;
        packed_ptr[offset++] = point.y;
        packed_ptr[offset++] = point.z;
        packed_ptr[offset++] = static_cast<float>(point.intensity);
        packed_ptr[offset++] = static_cast<float>(point.ring);
    }

    if (dst->buffer().eStorageMode() == kStorageModeExternalHandle)
    {
        auto* slot = static_cast<SharedBufferSlot*>(nullptr);
        for (auto& candidate : shared_buffer_slots_)
        {
            if (candidate.fd == static_cast<int>(dst->buffer().lBufferHandle()))
            {
                slot = &candidate;
                break;
            }
        }
        if (slot == nullptr)
        {
            return;
        }
        auto* header = static_cast<SharedBufferHeader*>(slot->mapped);
        __sync_synchronize();
        slot->sequence_counter = header->sequence + 1U;
        header->sequence = slot->sequence_counter;
        __sync_synchronize();
        buffer_registry_server_.RegisterToken(dst->buffer().strBufferToken(),
                                              static_cast<int>(dst->buffer().lBufferHandle()));
    }
}

void RsLidarSource::Stop()
{
    running_.store(false);

    if (driver_)
    {
        driver_->stop();
    }

    stuffed_cloud_queue_.push(nullptr);
    if (process_thread_.joinable())
    {
        process_thread_.join();
    }

    driver_.reset();
    ReleaseSharedBuffers();
}

bool RsLidarSource::EnsureSharedBufferSlot(std::size_t slot_index, std::size_t required_bytes)
{
    if (slot_index >= shared_buffer_slots_.size())
    {
        return false;
    }

    auto& slot = shared_buffer_slots_[slot_index];
    if (slot.fd >= 0 && slot.capacity_bytes >= required_bytes)
    {
        return true;
    }

    if (slot.mapped != nullptr)
    {
        ::munmap(slot.mapped, slot.capacity_bytes);
        slot.mapped = nullptr;
    }
    if (slot.fd >= 0)
    {
        ::close(slot.fd);
        slot.fd = -1;
    }

    const std::size_t total_bytes = sizeof(SharedBufferHeader) + required_bytes;

    int fd = ::memfd_create(slot.token.c_str(), MFD_CLOEXEC);
    if (fd < 0)
    {
        std::cerr << "[sensor_hub][lidar] memfd_create failed errno=" << errno << "\n";
        return false;
    }
    if (::ftruncate(fd, static_cast<off_t>(total_bytes)) != 0)
    {
        std::cerr << "[sensor_hub][lidar] ftruncate failed errno=" << errno << "\n";
        ::close(fd);
        return false;
    }

    void* mapped = ::mmap(nullptr, total_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (mapped == MAP_FAILED)
    {
        std::cerr << "[sensor_hub][lidar] mmap failed errno=" << errno << "\n";
        ::close(fd);
        return false;
    }

    slot.fd = fd;
    slot.mapped = mapped;
    slot.capacity_bytes = total_bytes;
    slot.sequence_counter = 0;
    return true;
}

void RsLidarSource::ReleaseSharedBuffers()
{
    buffer_registry_server_.Stop();
    for (auto& slot : shared_buffer_slots_)
    {
        if (slot.mapped != nullptr)
        {
            ::munmap(slot.mapped, slot.capacity_bytes);
            slot.mapped = nullptr;
        }
        if (slot.fd >= 0)
        {
            ::close(slot.fd);
            slot.fd = -1;
        }
        slot.capacity_bytes = 0;
    }
    shared_buffer_slots_.clear();
}

std::shared_ptr<LidarPointCloud> RsLidarSource::AcquireCloudBuffer()
{
    std::shared_ptr<LidarPointCloud> cloud = free_cloud_queue_.pop();
    if (cloud)
    {
        cloud->points.clear();
        cloud->height = 0;
        cloud->width = 0;
        cloud->is_dense = false;
        cloud->timestamp = 0.0;
        cloud->seq = 0;
        cloud->frame_id.clear();
        return cloud;
    }
    return std::make_shared<LidarPointCloud>();
}

void RsLidarSource::OnPointCloud(std::shared_ptr<LidarPointCloud> cloud)
{
    if (!cloud)
    {
        return;
    }
    stuffed_cloud_queue_.push(std::move(cloud));
}

void RsLidarSource::OnException(const robosense::lidar::Error& error)
{
    std::cerr << "[sensor_hub][lidar] rs_driver: " << error.toString() << "\n";
}

void RsLidarSource::ProcessThreadFunc()
{
    while (running_.load())
    {
        std::shared_ptr<LidarPointCloud> cloud = stuffed_cloud_queue_.popWait();
        if (!cloud)
        {
            continue;
        }

        if (frame_callback_)
        {
            CSyncLidarFrameData frame;
            FillSyncLidarFrame(&frame, cloud, frame_id_.fetch_add(1));
            frame_callback_(frame);
        }
        free_cloud_queue_.push(std::move(cloud));
    }
}

}  // namespace newsys
