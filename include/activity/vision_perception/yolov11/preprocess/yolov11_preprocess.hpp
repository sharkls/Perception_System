#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_PREPROCESS_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_PREPROCESS_HPP

#include <cstddef>
#include <cstdint>

#include "activity/vision_perception/idetector.hpp"
#include "activity/vision_perception/yolov11/yolov11_core.hpp"

namespace newsys
{

class YoloV11Preprocessor final
{
public:
    YoloV11Preprocessor() = default;
    ~YoloV11Preprocessor();

    bool Init(uint32_t input_size,
              uint32_t channels,
              cudaStream_t stream);

    bool Process(const VisionFrameContext& frame,
                 YoloV11DeviceTensor* tensor,
                 YoloV11PreprocessMeta* meta);

    uint32_t input_size() const { return input_size_; }
    uint32_t channels() const { return channels_; }
    float* device_buffer() const { return device_buffer_; }
    size_t device_elements() const { return device_elements_; }

private:
    bool EnsureBuffer();

    uint32_t input_size_{0};
    uint32_t channels_{3};
    cudaStream_t stream_{nullptr};
    float* device_buffer_{nullptr};
    size_t device_elements_{0};
};

}  // namespace newsys

#endif
