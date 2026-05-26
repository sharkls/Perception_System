#include "activity/lidar_perception/centerpoint/centerpoint_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>

#include <cuda_runtime.h>

#include "activity/common/activity_cli.hpp"
#include "activity/lidar_perception/pointcloud_cuda_preprocess.hpp"
#include "centerpoint.h"
#include "common.h"

namespace newsys
{

namespace
{

constexpr const char* kDefaultCenterPointPlan =
    NEW_SYSTEM_PROJECT_ROOT "/src/activity/lidar_perception/centerpoint/model/rpn_centerhead_sim.plan";
constexpr const char* kDefaultCenterPointScnOnnx =
    NEW_SYSTEM_PROJECT_ROOT "/src/activity/lidar_perception/centerpoint/model/centerpoint.scn.onnx";
constexpr uint32_t kCenterPointFeatureDim = 5U;

std::string ModelDirectory(const std::string& model_path)
{
    const std::size_t pos = model_path.find_last_of('/');
    if (pos == std::string::npos)
    {
        return {};
    }
    return model_path.substr(0, pos);
}

std::string ResolveScnModelPath(const std::string& plan_path)
{
    if (!plan_path.empty())
    {
        const std::string model_dir = ModelDirectory(plan_path);
        if (!model_dir.empty())
        {
            return model_dir + "/centerpoint.scn.onnx";
        }
    }
    return kDefaultCenterPointScnOnnx;
}

}  // namespace

struct CenterPointAdapter::Impl
{
    ~Impl()
    {
        if (device_points != nullptr)
        {
            cudaFree(device_points);
            device_points = nullptr;
        }
        if (stream != nullptr)
        {
            cudaStreamDestroy(stream);
            stream = nullptr;
        }
    }

    std::unique_ptr<CenterPoint> runtime;
    cudaStream_t stream{nullptr};
    float* device_points{nullptr};
    uint32_t device_capacity_points{0};
};

CenterPointAdapter::CenterPointAdapter() = default;

CenterPointAdapter::~CenterPointAdapter()
{
    if (device_raw_points_ != nullptr)
    {
        cudaFree(device_raw_points_);
        device_raw_points_ = nullptr;
    }
    if (device_counters_ != nullptr)
    {
        cudaFree(device_counters_);
        device_counters_ = nullptr;
    }
}

bool CenterPointAdapter::Init(const CenterPointRuntimeConfig& cfg)
{
    cfg_ = cfg;

    impl_ = std::make_unique<Impl>();
    const std::string plan_path = cfg_.model_path.empty() ? kDefaultCenterPointPlan : cfg_.model_path;
    const std::string scn_model_path = ResolveScnModelPath(plan_path);
    impl_->runtime = std::make_unique<CenterPoint>(plan_path, scn_model_path, cfg_.enable_timer);
    if (!impl_->runtime->valid())
    {
        std::cerr << "[lidar_perception][centerpoint] failed to create runtime\n";
        impl_.reset();
        return false;
    }

    if (impl_->runtime->prepare() != 0)
    {
        std::cerr << "[lidar_perception][centerpoint] failed to prepare runtime\n";
        impl_.reset();
        return false;
    }

    if (cudaStreamCreate(&impl_->stream) != cudaSuccess)
    {
        std::cerr << "[lidar_perception][centerpoint] failed to create cuda stream\n";
        impl_.reset();
        return false;
    }

    impl_->device_capacity_points = std::max<uint32_t>(1U, std::min<uint32_t>(cfg_.max_points, MAX_POINTS_NUM));
    if (cudaMalloc(reinterpret_cast<void**>(&impl_->device_points),
                   static_cast<std::size_t>(impl_->device_capacity_points) * kCenterPointFeatureDim * sizeof(float))
        != cudaSuccess)
    {
        std::cerr << "[lidar_perception][centerpoint] failed to allocate point buffer\n";
        impl_.reset();
        return false;
    }

    std::cout << "[lidar_perception][centerpoint] init success model="
              << plan_path
              << " scn_model=" << scn_model_path
              << " score_threshold=" << cfg_.score_threshold
              << " max_points=" << cfg_.max_points << "\n";
    return true;
}

bool CenterPointAdapter::EnsureDeviceCapacity(uint32_t point_count, uint32_t point_dim)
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

    if (device_counters_ == nullptr)
    {
        if (cudaMalloc(reinterpret_cast<void**>(&device_counters_), sizeof(host_counters_)) != cudaSuccess)
        {
            return false;
        }
    }
    return true;
}

bool CenterPointAdapter::Infer(const float* points,
                               uint32_t point_count,
                               uint32_t point_dim,
                               std::vector<CenterPointBox>* boxes)
{
    if (boxes == nullptr || impl_ == nullptr || impl_->runtime == nullptr || points == nullptr)
    {
        return false;
    }

    last_filter_stats_ = {};
    last_filter_stats_.input_points = point_count;
    boxes->clear();

    if (point_dim < 4U || point_count == 0U)
    {
        return true;
    }

    const uint32_t max_points = std::min<uint32_t>(point_count, impl_->device_capacity_points);
    if (!EnsureDeviceCapacity(max_points, point_dim))
    {
        return false;
    }

    last_filter_stats_.dropped_limit = point_count > max_points ? (point_count - max_points) : 0U;

    if (cudaMemcpyAsync(device_raw_points_,
                        points,
                        static_cast<std::size_t>(max_points) * point_dim * sizeof(float),
                        cudaMemcpyHostToDevice,
                        impl_->stream) != cudaSuccess)
    {
        return false;
    }
    if (cudaMemsetAsync(device_counters_, 0, sizeof(host_counters_), impl_->stream) != cudaSuccess)
    {
        return false;
    }
    if (LaunchCenterPointFilterKernel(device_raw_points_,
                                      max_points,
                                      point_dim,
                                      impl_->device_capacity_points,
                                      impl_->device_points,
                                      device_counters_,
                                      impl_->stream) != cudaSuccess)
    {
        return false;
    }
    if (cudaMemcpyAsync(host_counters_,
                        device_counters_,
                        sizeof(host_counters_),
                        cudaMemcpyDeviceToHost,
                        impl_->stream) != cudaSuccess)
    {
        return false;
    }
    cudaStreamSynchronize(impl_->stream);

    last_filter_stats_.valid_points = std::min<uint32_t>(host_counters_[0], impl_->device_capacity_points);
    last_filter_stats_.dropped_nan = host_counters_[1];
    if (last_filter_stats_.valid_points == 0U)
    {
        return true;
    }

    if (impl_->runtime->doinfer(impl_->device_points, last_filter_stats_.valid_points, impl_->stream) != 0)
    {
        std::cerr << "[lidar_perception][centerpoint] inference failed\n";
        return false;
    }

    for (const auto& pred : impl_->runtime->nms_pred_)
    {
        if (pred.score < cfg_.score_threshold)
        {
            continue;
        }
        CenterPointBox box;
        box.x = pred.x;
        box.y = pred.y;
        box.z = pred.z;
        box.w = pred.w;
        box.l = pred.l;
        box.h = pred.h;
        box.yaw = pred.rt;
        box.class_id = pred.id;
        box.score = pred.score;
        boxes->push_back(box);
    }
    return true;
}

}  // namespace newsys
