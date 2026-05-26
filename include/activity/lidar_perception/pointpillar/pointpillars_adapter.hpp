#ifndef NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_POINTPILLAR_POINTPILLARS_ADAPTER_HPP
#define NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_POINTPILLAR_POINTPILLARS_ADAPTER_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "pointpillar/lidar-postprocess.hpp"

namespace pointpillar
{
namespace lidar
{
class Core;
}  // namespace lidar
}  // namespace pointpillar

namespace newsys
{

struct PointPillarsRuntimeConfig
{
    std::string model_path;
    float score_threshold{0.5F};
    uint32_t max_points{200000};
    bool enable_timer{false};
};

class PointPillarsAdapter
{
public:
    struct FilterStats
    {
        uint32_t input_points{0};
        uint32_t valid_points{0};
        uint32_t dropped_nan{0};
        uint32_t dropped_range{0};
    };

    PointPillarsAdapter();
    ~PointPillarsAdapter();

    PointPillarsAdapter(const PointPillarsAdapter&) = delete;
    PointPillarsAdapter& operator=(const PointPillarsAdapter&) = delete;

    bool Init(const PointPillarsRuntimeConfig& cfg);
    bool Infer(const float* points,
               uint32_t point_count,
               uint32_t point_dim,
               std::vector<pointpillar::lidar::BoundingBox>* boxes);
    const FilterStats& last_filter_stats() const { return last_filter_stats_; }

private:
    bool EnsureDeviceCapacity(uint32_t point_count, uint32_t point_dim);
    PointPillarsRuntimeConfig cfg_;
    std::shared_ptr<pointpillar::lidar::Core> core_;
    void* stream_{nullptr};
    float* device_raw_points_{nullptr};
    float* device_filtered_points_{nullptr};
    uint32_t* device_counters_{nullptr};
    uint32_t raw_capacity_floats_{0};
    uint32_t filtered_capacity_points_{0};
    uint32_t host_counters_[3]{0, 0, 0};
    FilterStats last_filter_stats_;
};

}  // namespace newsys

#endif
