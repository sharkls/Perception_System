#ifndef NEW_SYSTEM_ACTIVITY_SENSOR_HUB_RADAR_RADAR_SOURCE_HPP
#define NEW_SYSTEM_ACTIVITY_SENSOR_HUB_RADAR_RADAR_SOURCE_HPP

#include <atomic>
#include <functional>
#include <string>

#include "CSyncSensorFrameData.h"

namespace newsys
{

class RadarSource
{
public:
    using RadarFrameCallback = std::function<void(const CSyncRadarFrameData&)>;

    explicit RadarSource(std::string source_name);
    ~RadarSource() = default;

    RadarSource(const RadarSource&) = delete;
    RadarSource& operator=(const RadarSource&) = delete;

    virtual bool Start(const RadarFrameCallback& callback) = 0;
    virtual void Stop() = 0;

    const std::string& source_name() const { return source_name_; }
    bool running() const { return running_.load(); }

protected:
    std::string source_name_;
    RadarFrameCallback frame_callback_;
    std::atomic<bool> running_{false};
};

}  // namespace newsys

#endif
