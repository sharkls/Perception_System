#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_VISION_PERCEPTION_ACTIVITY_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_VISION_PERCEPTION_ACTIVITY_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>

#include "activity/base/activity_base.hpp"
#include "activity/common/local_buffer_registry.hpp"
#include "core/fastdds/dds_reader.hpp"
#include "core/fastdds/dds_writer.hpp"
#include "activity/vision_perception/idetector.hpp"
#include "activity/vision_perception/tracking/itracker.hpp"

class CSyncCameraFrameData;
class CSyncSensorFrameData;

namespace newsys
{

struct VisionPerceptionConfig
{
    uint32_t domain_id{0};
    std::string comm_type{"shm"};
    uint32_t segment_size{32 * 1024 * 1024};
    bool enable_local_buffer{true};
    std::string registry_socket_path{"/tmp/new_system_buffer_registry.sock"};
    std::string camera_batch_subscribe_topic{"/time_sync/context"};
    std::string object_publish_topic{"/vision/objects"};
    std::string detector_type{"yolov11"};
    std::string model_root{"src/activity/vision_perception"};
    std::string model_path;
    uint32_t batch_size{1};
    float score_threshold{0.5f};
    uint32_t num_classes{0};
    uint32_t input_size{0};
};

struct VisionTrackingRuntimeConfig
{
    bool enable_tracking{false};
    std::string tracker_type{"bytetrack"};
    uint32_t tracker_buffer_size{30};
    uint32_t frame_rate{30};
    float track_high_thresh{0.6f};
    float track_low_thresh{0.1f};
    float match_thresh{0.8f};
    float new_track_thresh{0.7f};
    uint32_t class_history_len{5};
};

class VisionPerceptionActivity final : public ActivityBase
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
    bool SetupPublisher();
    bool SetupReader();
    bool SetupDetector();
    bool SetupTracker();
    void OnBatchMessage(const CSyncSensorFrameData& message, const DdsMessageInfo& info, void* data_handle);
    void ProcessVideoFrame(const CSyncCameraFrameData& message, const DdsMessageInfo& info);
    int AcquireLocalBufferFd(const std::string& socket_path, const std::string& token) const;
    bool ReleaseLocalBufferToken(const std::string& socket_path, const std::string& token) const;
    DdsConfig dds_cfg_;
    VisionPerceptionConfig cfg_;
    VisionTrackingRuntimeConfig tracking_cfg_;
    LocalBufferRegistryClient buffer_registry_client_;
    std::shared_ptr<DdsReader<CSyncSensorFrameData>> reader_{nullptr};
    std::shared_ptr<DdsWriter> writer_{nullptr};
    DetectorPtr detector_{nullptr};
    TrackerPtr tracker_{nullptr};
    std::unordered_map<uint32_t, uint64_t> last_processed_frame_by_camera_;
};

}  // namespace newsys

#endif
