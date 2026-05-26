#include "activity/sensor_hub/imu/imu_source.hpp"

namespace newsys
{

ImuSource::ImuSource(std::string source_name)
    : source_name_(std::move(source_name))
{
}

}  // namespace newsys
