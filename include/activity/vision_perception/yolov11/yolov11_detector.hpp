#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_DETECTOR_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_DETECTOR_HPP

#include <string>

#include "activity/vision_perception/idetector.hpp"
#include "activity/vision_perception/yolov11/postprocess/yolov11_postprocess.hpp"
#include "activity/vision_perception/yolov11/preprocess/yolov11_preprocess.hpp"
#include "activity/vision_perception/yolov11/yolov11_core.hpp"

namespace newsys
{

class YoloV11Detector final : public IDetector
{
public:
    std::string Name() const override { return "yolov11"; }
    bool Init(const std::string& model_root,
              const std::string& model_path,
              uint32_t batch_size,
              float score_threshold,
              uint32_t input_size,
              uint32_t num_classes) override;
    bool Detect(const VisionFrameContext& frame, VisionDetections* output) override;

private:
    std::string model_root_;
    std::string model_path_;
    uint32_t batch_size_{1};
    float score_threshold_{0.5f};
    float iou_threshold_{0.45f};
    uint32_t num_classes_{0};
    uint32_t input_size_{0};
    bool initialized_{false};
    std::unique_ptr<YoloV11Core> core_;
    std::unique_ptr<YoloV11Preprocessor> preprocessor_;
    std::unique_ptr<YoloV11Postprocessor> postprocessor_;
};

}  // namespace newsys

#endif
