#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_DETECTOR_FACTORY_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_DETECTOR_FACTORY_HPP

#include <memory>
#include <string>

#include "activity/vision_perception/idetector.hpp"

namespace newsys
{

class DetectorFactory
{
public:
    static DetectorPtr Create(const std::string& detector_type);
};

}  // namespace newsys

#endif
