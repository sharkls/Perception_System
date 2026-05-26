#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_IDETECTOR_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_IDETECTOR_HPP

#include <cstdint>
#include <array>
#include <memory>
#include <string>
#include <vector>

typedef struct NvBufSurface NvBufSurface;

namespace newsys
{

struct VisionFrameContext
{
    uint32_t camera_id{0};
    uint32_t frame_id{0};
    uint64_t timestamp_ms{0};
    uint32_t pixel_format{0};
    uint32_t memory_type{0};
    uint32_t width{0};
    uint32_t height{0};
    uint32_t plane_count{0};
    std::vector<uint32_t> plane_strides;
    std::vector<uint32_t> plane_offsets;
    std::vector<uint32_t> plane_bytes_used;
    int dmabuf_fd{-1};
    NvBufSurface* surface{nullptr};
    std::string token;
};

struct VisionDetection
{
    std::array<float, 4> bbox_xyxy{0.0f, 0.0f, 0.0f, 0.0f};
    float score{0.0f};
    int class_id{-1};
    int track_id{-1};
    std::vector<float> keypoints;
};

struct VisionDetections
{
    bool ok{false};
    std::string backend_name;
    bool tracking_enabled{false};
    std::string tracking_backend;
    uint32_t object_count{0};
    std::vector<VisionDetection> objects;
};

class IDetector
{
public:
    virtual ~IDetector() = default;

    virtual std::string Name() const = 0;
    virtual bool Init(const std::string& model_root,
                      const std::string& model_path,
                      uint32_t batch_size,
                      float score_threshold,
                      uint32_t input_size,
                      uint32_t num_classes) = 0;
    virtual bool Detect(const VisionFrameContext& frame, VisionDetections* output) = 0;
};

using DetectorPtr = std::unique_ptr<IDetector>;

}  // namespace newsys

#endif
