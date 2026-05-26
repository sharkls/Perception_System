#ifndef NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_GROUND_FILTER_PATCHWORKPP_GROUND_FILTER_HPP
#define NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_GROUND_FILTER_PATCHWORKPP_GROUND_FILTER_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace patchwork
{
class PatchWorkpp;
struct Params;
}

namespace newsys
{

struct PatchworkppGroundFilterConfig
{
    bool verbose{false};
    bool enable_rnr{true};
    bool enable_rvpf{true};
    bool enable_tgr{true};
    uint32_t num_iter{3};
    uint32_t num_lpr{20};
    uint32_t num_min_pts{10};
    float sensor_height{1.723F};
    float th_seeds{0.125F};
    float th_dist{0.125F};
    float max_range{80.0F};
    float min_range{2.7F};
    float uprightness_thr{0.707F};
    float adaptive_seed_selection_margin{-1.2F};
};

class PatchworkppGroundFilter
{
public:
    struct Stats
    {
        uint32_t input_points{0};
        uint32_t nonground_points{0};
        uint32_t removed_ground_points{0};
    };

    PatchworkppGroundFilter();
    ~PatchworkppGroundFilter();

    PatchworkppGroundFilter(const PatchworkppGroundFilter&) = delete;
    PatchworkppGroundFilter& operator=(const PatchworkppGroundFilter&) = delete;

    bool Init(const PatchworkppGroundFilterConfig& cfg);
    bool Filter(const float* points,
                uint32_t point_count,
                uint32_t point_dim,
                const float** output_points,
                uint32_t* output_point_count,
                uint32_t* output_point_dim);
    const Stats& last_stats() const { return last_stats_; }

private:
    PatchworkppGroundFilterConfig cfg_;
    std::unique_ptr<patchwork::PatchWorkpp> impl_;
    std::vector<float> filtered_points_;
    Stats last_stats_;
};

}  // namespace newsys

#endif
