#ifndef NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_CENTERPOINT_CENTERPOINT_ADAPTER_HPP
#define NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_CENTERPOINT_CENTERPOINT_ADAPTER_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace newsys
{

struct CenterPointRuntimeConfig
{
    std::string model_path;
    float score_threshold{0.5F};
    uint32_t max_points{200000};
    bool enable_timer{false};
};

struct CenterPointBox
{
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
    float w{0.0F};
    float l{0.0F};
    float h{0.0F};
    float yaw{0.0F};
    int class_id{0};
    float score{0.0F};
};

class CenterPointAdapter
{
public:
    struct FilterStats
    {
        uint32_t input_points{0};
        uint32_t valid_points{0};
        uint32_t dropped_nan{0};
        uint32_t dropped_limit{0};
    };

    CenterPointAdapter();
    ~CenterPointAdapter();

    CenterPointAdapter(const CenterPointAdapter&) = delete;
    CenterPointAdapter& operator=(const CenterPointAdapter&) = delete;

    bool Init(const CenterPointRuntimeConfig& cfg);
    bool Infer(const float* points,
               uint32_t point_count,
               uint32_t point_dim,
               std::vector<CenterPointBox>* boxes);
    const FilterStats& last_filter_stats() const { return last_filter_stats_; }

private:
    bool EnsureDeviceCapacity(uint32_t point_count, uint32_t point_dim);
    struct Impl;
    CenterPointRuntimeConfig cfg_;
    std::unique_ptr<Impl> impl_;
    float* device_raw_points_{nullptr};
    uint32_t* device_counters_{nullptr};
    uint32_t raw_capacity_floats_{0};
    uint32_t host_counters_[2]{0, 0};
    FilterStats last_filter_stats_;
};

}  // namespace newsys

#endif
