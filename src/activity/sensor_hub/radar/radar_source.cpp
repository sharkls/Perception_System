#include "activity/sensor_hub/radar/radar_source.hpp"

namespace newsys
{

RadarSource::RadarSource(std::string source_name)
    : source_name_(std::move(source_name))
{
}

}  // namespace newsys
