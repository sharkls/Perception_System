#ifndef NEW_SYSTEM_ACTIVITY_FUSION_TRACKING_FUSION_TRACKING_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_FUSION_TRACKING_FUSION_TRACKING_ACTIVITY_HPP

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "activity/base/activity_base.hpp"
#include "core/fastdds/dds_config.hpp"
#include "core/fastdds/dds_message_info.hpp"
#include "core/fastdds/dds_reader.hpp"
#include "core/fastdds/dds_writer.hpp"

class CVisionObjects;
class CVisionObject;

namespace newsys
{

struct FusionTrackingConfig
{
    uint32_t domain_id{0};
    std::string comm_type{"shm"};
    uint32_t segment_size{32 * 1024 * 1024};
    std::string object_subscribe_topic{"/vision/objects"};
    std::string arranged_publish_topic{"/fusion/vision_objects"};
    bool enable_publish{true};
    uint32_t min_confirm_hits{2};
    uint32_t max_lost_frames{10};
    bool sort_by_track_id{true};
};

struct FusionTrackRecord
{
    int32_t track_id{-1};
    int32_t class_id{-1};
    uint8_t source{0};
    uint8_t label{0};
    float x{0.0f};
    float y{0.0f};
    float w{0.0f};
    float h{0.0f};
    float yaw{0.0f};
    float vx{0.0f};
    float vy{0.0f};
    float confidence{0.0f};
    float fusioned_confidence{0.0f};
    uint32_t first_frame{0};
    uint32_t last_frame{0};
    uint32_t hit_count{0};
    uint32_t lost_frames{0};
    bool confirmed{false};
};

class FusionTrackingActivity final : public ActivityBase
{
public:
    using ActivityBase::ActivityBase;

protected:
    bool OnConfigure() override;
    bool OnActivate() override;
    void OnDeactivate() override;
    void OnShutdown() override;

private:
    bool LoadConfig();
    bool SetupReader();
    bool SetupWriter();
    void PublishArrangedObjects(uint32_t frame_id, uint64_t timestamp, uint8_t camera_id,
                                const std::vector<FusionTrackRecord>& arranged_tracks);
    void PruneStaleTracks(uint32_t frame_id);
    std::vector<FusionTrackRecord> ArrangeFrameObjects(const CVisionObjects& message);
    void OnVisionObjects(const CVisionObjects& message, const DdsMessageInfo& info, void* data_handle);
    FusionTrackingConfig cfg_;
    DdsConfig dds_cfg_;
    std::shared_ptr<DdsReader<CVisionObjects>> reader_{nullptr};
    std::shared_ptr<DdsWriter> writer_{nullptr};
    std::map<int32_t, FusionTrackRecord> track_cache_;
};

}  // namespace newsys

#endif
