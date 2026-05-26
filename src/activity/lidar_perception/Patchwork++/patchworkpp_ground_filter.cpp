#include "activity/lidar_perception/Patchwork++/patchworkpp_ground_filter.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <iostream>

#include "patchwork/patchworkpp.h"

namespace newsys
{

PatchworkppGroundFilter::PatchworkppGroundFilter() = default;

PatchworkppGroundFilter::~PatchworkppGroundFilter() = default;

bool PatchworkppGroundFilter::Init(const PatchworkppGroundFilterConfig& cfg)
{
    cfg_ = cfg;

    patchwork::Params params;
    params.verbose = cfg.verbose;
    params.enable_RNR = cfg.enable_rnr;
    params.enable_RVPF = cfg.enable_rvpf;
    params.enable_TGR = cfg.enable_tgr;
    params.num_iter = static_cast<int>(cfg.num_iter);
    params.num_lpr = static_cast<int>(cfg.num_lpr);
    params.num_min_pts = static_cast<int>(cfg.num_min_pts);
    params.sensor_height = static_cast<double>(cfg.sensor_height);
    params.th_seeds = static_cast<double>(cfg.th_seeds);
    params.th_dist = static_cast<double>(cfg.th_dist);
    params.max_range = static_cast<double>(cfg.max_range);
    params.min_range = static_cast<double>(cfg.min_range);
    params.uprightness_thr = static_cast<double>(cfg.uprightness_thr);
    params.adaptive_seed_selection_margin = static_cast<double>(cfg.adaptive_seed_selection_margin);

    impl_ = std::make_unique<patchwork::PatchWorkpp>(params);
    return true;
}

bool PatchworkppGroundFilter::Filter(const float* points,
                                     uint32_t point_count,
                                     uint32_t point_dim,
                                     const float** output_points,
                                     uint32_t* output_point_count,
                                     uint32_t* output_point_dim)
{
    if (output_points == nullptr || output_point_count == nullptr || output_point_dim == nullptr)
    {
        return false;
    }

    *output_points = points;
    *output_point_count = point_count;
    *output_point_dim = point_dim;

    last_stats_ = {};
    last_stats_.input_points = point_count;

    if (impl_ == nullptr || points == nullptr || point_count == 0U || point_dim < 3U)
    {
        last_stats_.nonground_points = point_count;
        return true;
    }

    Eigen::MatrixXf cloud(static_cast<int>(point_count), 4);
    for (uint32_t i = 0; i < point_count; ++i)
    {
        const std::size_t offset = static_cast<std::size_t>(i) * point_dim;
        cloud(static_cast<int>(i), 0) = points[offset + 0];
        cloud(static_cast<int>(i), 1) = points[offset + 1];
        cloud(static_cast<int>(i), 2) = points[offset + 2];
        cloud(static_cast<int>(i), 3) = point_dim >= 4U ? points[offset + 3] : 0.0F;
    }

    impl_->estimateGround(cloud);
    const Eigen::VectorXi nonground_indices = impl_->getNongroundIndices();
    filtered_points_.clear();
    filtered_points_.reserve(static_cast<std::size_t>(nonground_indices.size()) * point_dim);

    for (int i = 0; i < nonground_indices.size(); ++i)
    {
        const int idx = nonground_indices(i);
        if (idx < 0 || static_cast<uint32_t>(idx) >= point_count)
        {
            continue;
        }
        const std::size_t src_offset = static_cast<std::size_t>(idx) * point_dim;
        filtered_points_.insert(filtered_points_.end(), points + src_offset, points + src_offset + point_dim);
    }

    *output_points = filtered_points_.empty() ? nullptr : filtered_points_.data();
    *output_point_count = point_dim == 0U ? 0U : static_cast<uint32_t>(filtered_points_.size() / point_dim);
    *output_point_dim = point_dim;

    last_stats_.nonground_points = *output_point_count;
    last_stats_.removed_ground_points = point_count > *output_point_count
        ? (point_count - *output_point_count)
        : 0U;
    return true;
}

}  // namespace newsys
