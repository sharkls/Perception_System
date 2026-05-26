#include "activity/vision_perception/detector_factory.hpp"

#include "activity/vision_perception/yolov11/yolov11_detector.hpp"

namespace newsys
{

DetectorPtr DetectorFactory::Create(const std::string& detector_type)
{
    if (detector_type == "yolov11")
    {
        return std::make_unique<YoloV11Detector>();
    }
    return nullptr;
}

}  // namespace newsys
