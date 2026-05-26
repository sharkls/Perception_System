#include "activity/lidar_perception/pointpillar/pointpillars_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

#include <cuda_runtime.h>

#include "activity/lidar_perception/pointcloud_cuda_preprocess.hpp"
#include "pointpillar/pointpillar.hpp"

namespace newsys
{

namespace
{

constexpr const char* kDefaultPointPillarsPlan =
    NEW_SYSTEM_PROJECT_ROOT "/src/activity/lidar_perception/pointpillar/model/pointpillar.plan";
constexpr float kMinX = 0.0F;
constexpr float kMaxX = 69.12F;
constexpr float kMinY = -39.68F;
constexpr float kMaxY = 39.68F;
constexpr float kMinZ = -3.0F;
constexpr float kMaxZ = 1.0F;

pointpillar::lidar::CoreParameter BuildCoreParameter(const PointPillarsRuntimeConfig& cfg)
{
    pointpillar::lidar::VoxelizationParameter vp;
    vp.min_range = nvtype::Float3(0.0F, -39.68F, -3.0F);
    vp.max_range = nvtype::Float3(69.12F, 39.68F, 1.0F);
    vp.voxel_size = nvtype::Float3(0.16F, 0.16F, 4.0F);
    vp.grid_size = vp.compute_grid_size(vp.max_range, vp.min_range, vp.voxel_size);
    vp.max_voxels = 40000;
    vp.max_points_per_voxel = 32;
    vp.max_points = std::max<uint32_t>(cfg.max_points, 1U);
    vp.num_feature = 4;

    pointpillar::lidar::PostProcessParameter pp;
    pp.min_range = vp.min_range;
    pp.max_range = vp.max_range;
    pp.feature_size = nvtype::Int2(vp.grid_size.x / 2, vp.grid_size.y / 2);
    pp.score_thresh = cfg.score_threshold;

    pointpillar::lidar::CoreParameter param;
    param.voxelization = vp;
    param.lidar_model = cfg.model_path.empty() ? kDefaultPointPillarsPlan : cfg.model_path;
    param.lidar_post = pp;
    return param;
}

}  // namespace

PointPillarsAdapter::PointPillarsAdapter() = default;

PointPillarsAdapter::~PointPillarsAdapter()
{
    if (device_raw_points_ != nullptr)
    {
        cudaFree(device_raw_points_);
        device_raw_points_ = nullptr;
    }
    if (device_filtered_points_ != nullptr)
    {
        cudaFree(device_filtered_points_);
        device_filtered_points_ = nullptr;
    }
    if (device_counters_ != nullptr)
    {
        cudaFree(device_counters_);
        device_counters_ = nullptr;
    }
    if (stream_ != nullptr)
    {
        cudaStreamDestroy(static_cast<cudaStream_t>(stream_));
        stream_ = nullptr;
    }
}

bool PointPillarsAdapter::Init(const PointPillarsRuntimeConfig& cfg)
{
    cfg_ = cfg;
    pointpillar::lidar::CoreParameter param = BuildCoreParameter(cfg_);
    core_ = pointpillar::lidar::create_core(param);
    if (!core_)
    {
        std::cerr << "[lidar_perception][pointpillars] failed to create core\n";
        return false;
    }

    core_->set_timer(cfg_.enable_timer);
    core_->print();

    cudaStream_t stream = nullptr;
    if (cudaStreamCreate(&stream) != cudaSuccess)
    {
        std::cerr << "[lidar_perception][pointpillars] failed to create cuda stream\n";
        core_.reset();
        return false;
    }
    stream_ = stream;

    std::cout << "[lidar_perception][pointpillars] init success model="
              << (cfg_.model_path.empty() ? kDefaultPointPillarsPlan : cfg_.model_path)
              << " score_threshold=" << cfg_.score_threshold
              << " max_points=" << cfg_.max_points << "\n";
    return true;
}

bool PointPillarsAdapter::EnsureDeviceCapacity(uint32_t point_count, uint32_t point_dim)
{
    const uint32_t required_raw_floats = point_count * point_dim;
    if (required_raw_floats > raw_capacity_floats_)
    {
        if (device_raw_points_ != nullptr)
        {
            cudaFree(device_raw_points_);
            device_raw_points_ = nullptr;
        }
        if (cudaMalloc(reinterpret_cast<void**>(&device_raw_points_),
                       static_cast<std::size_t>(required_raw_floats) * sizeof(float)) != cudaSuccess)
        {
            return false;
        }
        raw_capacity_floats_ = required_raw_floats;
    }

    const uint32_t required_filtered_points = std::min<uint32_t>(point_count, cfg_.max_points);
    if (required_filtered_points > filtered_capacity_points_)
    {
        if (device_filtered_points_ != nullptr)
        {
            cudaFree(device_filtered_points_);
            device_filtered_points_ = nullptr;
        }
        if (cudaMalloc(reinterpret_cast<void**>(&device_filtered_points_),
                       static_cast<std::size_t>(required_filtered_points) * 4U * sizeof(float)) != cudaSuccess)
        {
            return false;
        }
        filtered_capacity_points_ = required_filtered_points;
    }

    if (device_counters_ == nullptr)
    {
        if (cudaMalloc(reinterpret_cast<void**>(&device_counters_), sizeof(host_counters_)) != cudaSuccess)
        {
            return false;
        }
    }
    return true;
}

bool PointPillarsAdapter::Infer(const float* points,
                                uint32_t point_count,
                                uint32_t point_dim,
                                std::vector<pointpillar::lidar::BoundingBox>* boxes)
{
    if (!core_ || boxes == nullptr || points == nullptr)
    {
        return false;
    }

    last_filter_stats_ = {};
    last_filter_stats_.input_points = point_count;
    if (point_dim < 4U || point_count == 0U)
    {
        boxes->clear();
        return true;
    }

    if (!EnsureDeviceCapacity(point_count, point_dim))
    {
        return false;
    }

    cudaStream_t stream = static_cast<cudaStream_t>(stream_);
    if (cudaMemcpyAsync(device_raw_points_,
                        points,
                        static_cast<std::size_t>(point_count) * point_dim * sizeof(float),
                        cudaMemcpyHostToDevice,
                        stream) != cudaSuccess)
    {
        return false;
    }
    if (cudaMemsetAsync(device_counters_, 0, sizeof(host_counters_), stream) != cudaSuccess)
    {
        return false;
    }
    if (LaunchPointPillarsFilterKernel(device_raw_points_,
                                       point_count,
                                       point_dim,
                                       filtered_capacity_points_,
                                       kMinX,
                                       kMaxX,
                                       kMinY,
                                       kMaxY,
                                       kMinZ,
                                       kMaxZ,
                                       device_filtered_points_,
                                       device_counters_,
                                       stream) != cudaSuccess)
    {
        return false;
    }
    if (cudaMemcpyAsync(host_counters_,
                        device_counters_,
                        sizeof(host_counters_),
                        cudaMemcpyDeviceToHost,
                        stream) != cudaSuccess)
    {
        return false;
    }
    cudaStreamSynchronize(stream);

    last_filter_stats_.valid_points = std::min<uint32_t>(host_counters_[0], filtered_capacity_points_);
    last_filter_stats_.dropped_nan = host_counters_[1];
    last_filter_stats_.dropped_range = host_counters_[2];
    if (last_filter_stats_.valid_points == 0U)
    {
        boxes->clear();
        return true;
    }

    *boxes = core_->forward_device(device_filtered_points_, static_cast<int>(last_filter_stats_.valid_points), stream_);
    cudaStreamSynchronize(stream);
    return true;
}

}  // namespace newsys
