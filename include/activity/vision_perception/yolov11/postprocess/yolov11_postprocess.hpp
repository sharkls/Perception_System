#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_POSTPROCESS_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_POSTPROCESS_HPP

#include <cstdint>
#include <vector>

#include "activity/vision_perception/idetector.hpp"
#include "activity/vision_perception/yolov11/yolov11_core.hpp"

namespace newsys
{

class YoloV11Postprocessor final
{
public:
    YoloV11Postprocessor() = default;

    struct DeviceDetection
    {
        float x1{0.0f};
        float y1{0.0f};
        float x2{0.0f};
        float y2{0.0f};
        float score{0.0f};
        int class_id{-1};
    };

    bool Init(uint32_t num_classes,
              float score_threshold,
              float iou_threshold);

    std::vector<VisionDetection> Decode(const YoloV11DeviceTensor& raw_output,
                                        const YoloV11PreprocessMeta& meta,
                                        const nvinfer1::Dims& output_shape) const;

private:
    uint32_t num_classes_{0};
    float score_threshold_{0.5f};
    float iou_threshold_{0.45f};
};

}  // namespace newsys

#endif
